#include "patrol.h"
#include "video.h"
#include "dispatch.h"

#include <webots/camera.h>
#include <webots/display.h>
#include <webots/inertial_unit.h>
#include <webots/keyboard.h>
#include <webots/led.h>
#include <webots/lidar.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/range_finder.h>
#include <webots/robot.h>
#include <webots/speaker.h>
#include <webots/supervisor.h>
#include <webots/touch_sensor.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef enum { PATROL, LIDAR_LAB, DEPTH_LAB } World;
typedef enum { MANUAL, AUTO, STOPPED, EXERCISE } Drive;

typedef struct {
  WbDeviceTag rgb[4];
  WbDeviceTag lidar, front, rear, imu, panel, beacon, speaker, radio;
  WbDeviceTag left, right, encoder_left, encoder_right, bumper_front, bumper_rear;
  WbNodeRef robot, blocker, intruder, camera_probe;
} Devices;

typedef struct {
  double front_min, rear_min, initial_lidar, blue_range, teal_range;
  double start_x, start_y, max_motion, detour, max_truth_error, rotation_total, previous_yaw;
  int detour_plans, collisions, authorized_seen;
  bool have_detour, front_stop, rear_stop, stick_stop;
  unsigned camera_views;
} Verification;

typedef struct {
  Devices dev;
  World world;
  Drive drive;
  Pose pose;
  Map map;
  Scan scan;
  Route route;
  Video video;
  Verification qa;
  int step, tick, goal, lane, incident, confirmation, checkpoints, dumps;
  int exercise_phase, verify;
  double now, yaw_offset, previous_left, previous_right, speed, next_plan, actor_start;
  double exercise_start, exercise_phase_time, exercise_yaw_total, last_confirmed, next_status, last_alarm;
  bool io, odom_ready, alarm, armed, intruder_active, block_active, block_scheduled, intruder_scheduled;
  unsigned old_keys;
  char output[FILE_PATH_SIZE], sound[FILE_PATH_SIZE];
  const char *state;
} Patrol;

enum {
  TURN_LEFT = 1u << 0, TURN_RIGHT = 1u << 1, FORWARD = 1u << 2, REVERSE = 1u << 3,
  KEY_AUTO = 1u << 4, KEY_MANUAL = 1u << 5, KEY_STOP = 1u << 6, KEY_EXERCISE = 1u << 7,
  KEY_ACTOR = 1u << 8, KEY_BLOCK = 1u << 9, KEY_CLEAR = 1u << 10, KEY_DUMP = 1u << 11,
  KEY_VIDEO = 1u << 12, KEY_LANE_1 = 1u << 13, KEY_LANE_2 = 1u << 14, KEY_LANE_3 = 1u << 15
};

static const Point checkpoints[] = {
  {5.65, -3.8}, {5.65, 0}, {-5.85, 0}, {-5.85, 3.75},
  {5.70, 3.75}, {5.70, 0}, {5.65, -3.80}, {-5.85, -3.80}
};

static const char *mode_name(Drive drive) {
  const char *names[] = {"MANUAL", "PATROL", "STOP", "LAB DEMO"};
  return names[drive];
}

static const char *source_name(HitSource source) {
  const char *names[] = {"LIDAR", "FRONT TOF", "REAR TOF"};
  return names[source];
}

static Devices devices(void) {
  return (Devices){
    .lidar = wb_robot_get_device("lidar_2d"),
    .front = wb_robot_get_device("tof_front"),
    .rear = wb_robot_get_device("tof_rear"),
    .rgb = {wb_robot_get_device("rgb_front"), wb_robot_get_device("rgb_left"),
            wb_robot_get_device("rgb_rear"), wb_robot_get_device("rgb_right")},
    .imu = wb_robot_get_device("imu"),
    .panel = wb_robot_get_device("sensor_panel"),
    .beacon = wb_robot_get_device("status_beacon"),
    .speaker = wb_robot_get_device("alarm_speaker"),
    .radio = wb_robot_get_device("alarm_radio"),
    .left = wb_robot_get_device("left_motor"),
    .right = wb_robot_get_device("right_motor"),
    .encoder_left = wb_robot_get_device("left_encoder"),
    .encoder_right = wb_robot_get_device("right_encoder"),
    .bumper_front = wb_robot_get_device("front_bumper"),
    .bumper_rear = wb_robot_get_device("rear_bumper"),
    .robot = wb_supervisor_node_get_self(),
    .blocker = wb_supervisor_node_get_from_def("AISLE_BLOCK"),
    .intruder = wb_supervisor_node_get_from_def("INTRUDER"),
    .camera_probe = wb_supervisor_node_get_from_def("CAMERA_PROBE")
  };
}

static void enable_devices(const Patrol *p) {
  const Devices d = p->dev;
  wb_keyboard_enable(p->step);
  wb_inertial_unit_enable(d.imu, p->step);
  wb_position_sensor_enable(d.encoder_left, p->step);
  wb_position_sensor_enable(d.encoder_right, p->step);
  wb_touch_sensor_enable(d.bumper_front, p->step);
  wb_touch_sensor_enable(d.bumper_rear, p->step);
  wb_lidar_enable(d.lidar, 4 * p->step);
  wb_lidar_enable_point_cloud(d.lidar);
  wb_range_finder_enable(d.front, 4 * p->step);
  wb_range_finder_enable(d.rear, 4 * p->step);
  for (int i = 0; i < 4; ++i) {
    wb_camera_enable(d.rgb[i], 5 * p->step);
    wb_camera_recognition_enable(d.rgb[i], 5 * p->step);
  }
  wb_motor_set_position(d.left, INFINITY);
  wb_motor_set_position(d.right, INFINITY);
  wb_motor_set_velocity(d.left, 0);
  wb_motor_set_velocity(d.right, 0);
}

static void set_node_position(WbNodeRef node, double x, double y, double z) {
  if (node)
    wb_supervisor_field_set_sf_vec3f(wb_supervisor_node_get_field(node, "translation"), (double[]){x, y, z});
}

static void reset_lane(Patrol *p, int lane) {
  p->lane = lane;
  const double y = lane * 1.63;
  set_node_position(p->dev.robot, 0, y, 0.004);
  wb_supervisor_field_set_sf_rotation(wb_supervisor_node_get_field(p->dev.robot, "rotation"),
                                      (double[]){0, 0, 1, 0});
  wb_supervisor_node_reset_physics(p->dev.robot);
  wb_motor_set_velocity(p->dev.left, 0);
  wb_motor_set_velocity(p->dev.right, 0);
  p->pose = (Pose){0, y, 0};
  p->odom_ready = false;
  p->exercise_phase = 0;
  p->exercise_start = p->exercise_phase_time = p->now;
  memset(&p->map, 0, sizeof(p->map));
  scan_clear(&p->scan);
}

static void block_aisle(Patrol *p, bool on) {
  p->block_active = on;
  if (!on)
    set_node_position(p->dev.blocker, -18, -18, 0.46);
  else if (p->world == PATROL)
    set_node_position(p->dev.blocker, -1.25, -3.80, 0.46);
  else if (p->world == LIDAR_LAB)
    set_node_position(p->dev.blocker, -1.1, -1.4, 0.45);
  else
    set_node_position(p->dev.blocker, -0.64, -0.43, 0.06);
  if (p->world == PATROL)
    printf("[scenario %.2f] aisle blocker %s\n", p->now, on ? "deployed" : "removed");
}

static void show_actor(Patrol *p, bool on) {
  p->intruder_active = on;
  p->actor_start = p->now;
  if (!on)
    set_node_position(p->dev.intruder, -20, -20, 0);
  printf("[scenario %.2f] restricted visitor %s\n", p->now, on ? "entered" : "left");
}

static void update_scenario(Patrol *p) {
  if (p->world != PATROL)
    return;
  if (!p->block_scheduled && p->now >= 5.5) {
    p->block_scheduled = true;
    block_aisle(p, true);
  }
  if (!p->intruder_scheduled && p->now >= 28) {
    p->intruder_scheduled = true;
    show_actor(p, true);
  }
  if (p->intruder_active)
    set_node_position(p->dev.intruder, 5.75, fmax(-1.92, 1.45 - (p->now - p->actor_start) * 0.37), 0);
}

static bool prepare_output(Patrol *p) {
  char root[FILE_PATH_SIZE];
  if (!project_directory(root))
    return false;
  const int sound_length = snprintf(p->sound, sizeof(p->sound), "%s/assets/alert.wav", root);
  const char *category = p->world == PATROL ? "patrol" : p->world == LIDAR_LAB ? "lidar" : "depth";
  if (sound_length < 0 || sound_length >= (int)sizeof(p->sound) || !output_directory(category, p->output))
    return false;
  return video_init(&p->video, p->output, wb_camera_get_width(p->dev.rgb[0]), wb_camera_get_height(p->dev.rgb[0]),
                    p->world == PATROL);
}

static const char *const camera_names[] = {"front", "left", "rear", "right"};

static void log_alert(Patrol *p, int camera, double position_x, double position_y, const WbCameraRecognitionObject *object) {
  char filename[FILE_PATH_SIZE + 48];
  snprintf(filename, sizeof(filename), "%s/events.csv", p->output);
  FILE *log = fopen(filename, "a");
  if (log) {
    if (ftell(log) == 0) {
      fseek(log, 0, SEEK_END);
      if (ftell(log) == 0)
        fprintf(log, "event,time_s,robot_x_m,robot_y_m,yaw_rad,actor_x_m,actor_y_m,object_id,model,camera_id,image,video\n");
    }
    fprintf(log, "%d,%.3f,%.3f,%.3f,%.4f,%.3f,%.3f,%d,%s,%s,alert_%03d.jpg,alert_%03d.avi\n",
            p->incident, p->now, p->pose.x, p->pose.y, p->pose.yaw, position_x, position_y,
            object->id, object->model, camera_names[camera], p->incident, p->incident);
    fclose(log);
  }
  snprintf(filename, sizeof(filename), "%s/alert_%03d.jpg", p->output, p->incident);
  if (wb_camera_save_image(p->dev.rgb[camera], filename, 92) != 0)
    fprintf(stderr, "Cannot write alert image: %s\n", filename);
  video_start_alert(&p->video, p->incident, p->now);
  if (!dispatch_alert(p->dev.radio, filename, p->incident, p->now, position_x, position_y))
    fputs("ARGUS: operator alert could not be sent; local event saved.\n", stderr);
}

static void update_recognition(Patrol *p) {
  if (p->world != PATROL)
    return;
  const WbCameraRecognitionObject *person = NULL;
  static const double offset_x[] = {.045, 0, -.045, 0};
  static const double offset_y[] = {0, .045, 0, -.045};
  int selected = 0;
  double x = 0, y = 0;
  for (int camera = 0; camera < 4 && !person; ++camera) {
    const double angle = camera * PI / 2;
    const WbCameraRecognitionObject *objects = wb_camera_recognition_get_objects(p->dev.rgb[camera]);
    const int count = wb_camera_recognition_get_number_of_objects(p->dev.rgb[camera]);
    for (int i = 0; i < count; ++i) {
      const WbCameraRecognitionObject *object = &objects[i];
      if (strcmp(object->model, "authorized_worker") == 0)
        ++p->qa.authorized_seen;
      if (strcmp(object->model, "restricted_person") != 0 || object->size_on_image[1] < 8)
        continue;
      const double local_x = offset_x[camera] - 0.272 + cos(angle) * object->position[0] - sin(angle) * object->position[1];
      const double local_y = offset_y[camera] + sin(angle) * object->position[0] + cos(angle) * object->position[1];
      const double co = cos(p->pose.yaw), si = sin(p->pose.yaw);
      x = p->pose.x + local_x * co - local_y * si;
      y = p->pose.y + local_x * si + local_y * co;
      if (x < 4.45 || x > 6.8 || y < -2.37 || y > 2.40)
        continue;
      person = object;
      selected = camera;
      break;
    }
  }
  if (!person) {
    p->confirmation = 0;
    if (p->now - p->last_confirmed > 1.25)
      p->armed = true;
    return;
  }
  p->last_confirmed = p->now;
  if (++p->confirmation < 3 || !p->armed || p->alarm)
    return;
  p->alarm = true;
  p->armed = false;
  p->last_alarm = p->now;
  ++p->incident;
  printf("[ALERT %03d] time %.2f s; actor (%.2f, %.2f); robot (%.2f, %.2f)\n",
         p->incident, p->now, x, y, p->pose.x, p->pose.y);
  if (p->io) {
    wb_speaker_play_sound(p->dev.speaker, p->dev.speaker, p->sound, 0.65, 1.0, 0.0, false);
    log_alert(p, selected, x, y, person);
  }
}

static void update_odometry(Patrol *p) {
  const double left = wb_position_sensor_get_value(p->dev.encoder_left);
  const double right = wb_position_sensor_get_value(p->dev.encoder_right);
  const double imu_yaw = wb_inertial_unit_get_roll_pitch_yaw(p->dev.imu)[2];
  if (!p->odom_ready) {
    p->yaw_offset = wrap_angle(p->pose.yaw - imu_yaw);
    p->odom_ready = true;
  } else {
    const double dl = (left - p->previous_left) * WHEEL_RADIUS;
    const double dr = (right - p->previous_right) * WHEEL_RADIUS;
    const double new_yaw = wrap_angle(imu_yaw + p->yaw_offset);
    const double yaw_change = wrap_angle(new_yaw - p->pose.yaw);
    const double heading = p->pose.yaw + 0.5 * yaw_change;
    const double distance = (dl + dr) * 0.5;
    p->pose.x += cos(heading) * distance;
    p->pose.y += sin(heading) * distance;
    p->pose.yaw = new_yaw;
    if (p->drive == EXERCISE && p->world == LIDAR_LAB)
      p->exercise_yaw_total += fabs(yaw_change);
    p->speed = distance / (p->step * 0.001);
  }
  p->previous_left = left;
  p->previous_right = right;
}

static void update_scans(Patrol *p) {
  const Devices d = p->dev;
  const float *ranges = wb_lidar_get_range_image(d.lidar);
  const int count = wb_lidar_get_horizontal_resolution(d.lidar);
  const double max_range = wb_lidar_get_max_range(d.lidar);
  scan_clear(&p->scan);
  scan_lidar(&p->scan, ranges, count, max_range);
  scan_depth(&p->scan, wb_range_finder_get_range_image(d.front), wb_range_finder_get_width(d.front),
             wb_range_finder_get_height(d.front), wb_range_finder_get_fov(d.front), FRONT_HIT);
  scan_depth(&p->scan, wb_range_finder_get_range_image(d.rear), wb_range_finder_get_width(d.rear),
             wb_range_finder_get_height(d.rear), wb_range_finder_get_fov(d.rear), REAR_HIT);
  map_integrate(&p->map, p->pose, &p->scan, ranges, count, max_range, p->now);
  if (p->tick == 4) {
    p->qa.initial_lidar = ranges[count / 2];
    p->qa.front_min = p->scan.front_min;
    p->qa.rear_min = p->scan.rear_min;
    p->qa.blue_range = ranges[(int)(count * (PI + atan2(1, 2)) / (2 * PI))];
    p->qa.teal_range = ranges[(int)(count * (PI - atan2(1.4, 3)) / (2 * PI))];
  }
}

static void export_depth(const char *path, WbDeviceTag sensor) {
  FILE *f = fopen(path, "w");
  if (!f)
    return;
  const int w = wb_range_finder_get_width(sensor), h = wb_range_finder_get_height(sensor);
  const float *pixels = wb_range_finder_get_range_image(sensor);
  for (int row = 0; row < h; ++row) {
    for (int col = 0; col < w; ++col) {
      if (col)
        fputc(',', f);
      if (isfinite(pixels[row * w + col]))
        fprintf(f, "%.4f", pixels[row * w + col]);
    }
    fputc('\n', f);
  }
  fclose(f);
}

static void dump_sensors(Patrol *p) {
  if (!p->io)
    return;
  char path[FILE_PATH_SIZE + 48];
  const int index = ++p->dumps;
  snprintf(path, sizeof(path), "%s/lidar_%03d.csv", p->output, index);
  FILE *f = fopen(path, "w");
  if (f) {
    const float *range = wb_lidar_get_range_image(p->dev.lidar);
    const int count = wb_lidar_get_horizontal_resolution(p->dev.lidar);
    fprintf(f, "index,angle_deg,distance_m\n");
    for (int i = 0; i < count; ++i) {
      fprintf(f, "%d,%.3f,", i, 180.0 - (i + 0.5) * 360.0 / count);
      if (isfinite(range[i]))
        fprintf(f, "%.5f", range[i]);
      fputc('\n', f);
    }
    fclose(f);
  }
  snprintf(path, sizeof(path), "%s/front_%03d.csv", p->output, index);
  export_depth(path, p->dev.front);
  snprintf(path, sizeof(path), "%s/rear_%03d.csv", p->output, index);
  export_depth(path, p->dev.rear);
  for (int i = 0; i < 4; ++i) {
    snprintf(path, sizeof(path), "%s/rgb_%s_%03d.jpg", p->output, camera_names[i], index);
    wb_camera_save_image(p->dev.rgb[i], path, 89);
  }
  printf("[snapshot %.2f] capture %03d saved in %s\n", p->now, index, p->output);
}

static unsigned read_keyboard(void) {
  unsigned keys = 0;
  int raw;
  while ((raw = wb_keyboard_get_key()) != -1) {
    switch (raw & WB_KEYBOARD_KEY) {
      case WB_KEYBOARD_LEFT: keys |= TURN_LEFT; break;
      case WB_KEYBOARD_RIGHT: keys |= TURN_RIGHT; break;
      case WB_KEYBOARD_UP: keys |= FORWARD; break;
      case WB_KEYBOARD_DOWN: keys |= REVERSE; break;
      case 'A': case 0x0424: keys |= KEY_AUTO; break;     // Ф
      case 'M': case 0x042C: keys |= KEY_MANUAL; break;   // Ь
      case ' ': keys |= KEY_STOP; break;
      case 'G': case 0x041F: keys |= KEY_EXERCISE; break; // П
      case 'I': case 0x0428: keys |= KEY_ACTOR; break;    // Ш
      case 'B': case 0x0418: keys |= KEY_BLOCK; break;    // И
      case 'C': case 0x0421: keys |= KEY_CLEAR; break;    // С
      case 'T': case 0x0415: keys |= KEY_DUMP; break;     // Е
      case 'V': case 0x041C: keys |= KEY_VIDEO; break;    // М
      case '1': keys |= KEY_LANE_1; break;
      case '2': keys |= KEY_LANE_2; break;
      case '3': keys |= KEY_LANE_3; break;
    }
  }
  return keys;
}

static void apply_keys(Patrol *p, unsigned keys) {
  const unsigned pressed = keys & ~p->old_keys;
  p->old_keys = keys;
  if (pressed & KEY_STOP)
    p->drive = STOPPED;
  if (pressed & KEY_MANUAL || (pressed & (FORWARD | REVERSE | TURN_LEFT | TURN_RIGHT) && !(pressed & KEY_STOP)))
    p->drive = MANUAL;
  if (pressed & KEY_AUTO && p->world == PATROL) {
    p->drive = AUTO;
    p->next_plan = 0;
  }
  if (pressed & KEY_EXERCISE && p->world != PATROL) {
    if (p->world == DEPTH_LAB)
      reset_lane(p, p->lane);
    else {
      p->exercise_start = p->now;
      p->exercise_yaw_total = 0;
    }
    p->drive = EXERCISE;
  }
  if (p->world == DEPTH_LAB && (pressed & (KEY_LANE_1 | KEY_LANE_2 | KEY_LANE_3))) {
    reset_lane(p, pressed & KEY_LANE_2 ? 1 : pressed & KEY_LANE_3 ? -1 : 0);
    p->drive = MANUAL;
  }
  if (pressed & KEY_BLOCK) {
    p->block_scheduled = true;
    block_aisle(p, !p->block_active);
  }
  if (pressed & KEY_ACTOR && p->world == PATROL) {
    p->intruder_scheduled = true;
    show_actor(p, !p->intruder_active);
  }
  if (pressed & KEY_CLEAR) {
    p->alarm = false;
    wb_speaker_stop(p->dev.speaker, NULL);
  }
  if (pressed & KEY_DUMP)
    dump_sensors(p);
  if (pressed & KEY_VIDEO && p->io)
    video_set_patrol(&p->video, !p->video.patrol_enabled);
}

static Motion auto_motion(Patrol *p) {
  Point target = checkpoints[p->goal];
  if (hypot(target.x - p->pose.x, target.y - p->pose.y) < 0.34) {
    ++p->checkpoints;
    p->goal = (p->goal + 1) % (sizeof(checkpoints) / sizeof(checkpoints[0]));
    p->next_plan = 0;
    printf("[patrol %.2f] checkpoint %d; next %d\n", p->now, p->checkpoints, p->goal + 1);
    target = checkpoints[p->goal];
  }
  if (p->now >= p->next_plan) {
    map_inflate(&p->map, p->now, 8, 5.8);
    if (plan_route(&p->map, p->pose, target, &p->route) && p->route.count > 1 && p->goal == 0 && p->block_active)
      ++p->qa.detour_plans;
    p->next_plan = p->now + 0.32;
  }
  p->state = p->route.count ? "FOLLOWING ROUTE" : "WAIT: NO CLEAR ROUTE";
  return follow_route(&p->map, p->pose, &p->route);
}

static Motion lab_motion(Patrol *p) {
  const double dt = p->now - p->exercise_start;
  if (p->world == LIDAR_LAB) {
    if (p->exercise_yaw_total >= 2 * PI)
      p->state = "SWEEP COMPLETE";
    else if (dt > 11.5)
      p->state = "SWEEP INCOMPLETE";
    else {
      p->state = "SWEEP IN PLACE";
      return (Motion){0, 0.72};
    }
  } else {
    if (p->exercise_phase == 0 && dt >= 0.22) {
      p->exercise_phase = 1;
      p->exercise_phase_time = p->now;
    }
    if (p->exercise_phase == 1 && p->now - p->exercise_phase_time > 5) {
      p->exercise_phase = 2;
      p->exercise_phase_time = p->now;
    }
    if (p->exercise_phase == 2 && p->now - p->exercise_phase_time > 8)
      p->exercise_phase = 3;
    if (p->exercise_phase == 1) {
      p->state = "APPROACH FRONT TARGET";
      return (Motion){0.28, 0};
    }
    if (p->exercise_phase == 2) {
      p->state = "APPROACH REAR TARGET";
      return (Motion){-0.23, 0};
    }
    p->state = p->exercise_phase == 3 ? "EXERCISE COMPLETE" : "WAIT: SENSOR SETTLE";
  }
  return (Motion){0, 0};
}

static bool hit_bumper(Patrol *p) {
  return wb_touch_sensor_get_value(p->dev.bumper_front) > 0 ||
         wb_touch_sensor_get_value(p->dev.bumper_rear) > 0;
}

static void drive_robot(Patrol *p, unsigned keys) {
  Motion motion = {0, 0};
  p->state = "HOLD";
  if (p->alarm) {
    p->state = "ALARM - C TO ACKNOWLEDGE";
  } else if (p->drive == AUTO) {
    motion = auto_motion(p);
  } else if (p->drive == EXERCISE) {
    motion = lab_motion(p);
  } else if (p->drive == MANUAL) {
    motion.linear = (keys & FORWARD ? 0.40 : 0.0) - (keys & REVERSE ? 0.26 : 0.0);
    motion.angular = (keys & TURN_LEFT ? 0.97 : 0.0) - (keys & TURN_RIGHT ? 0.97 : 0.0);
    p->state = "ARROWS TO DRIVE";
  }
  const Hit *hit = motion_obstacle(&p->scan, motion);
  const bool bumper = hit_bumper(p);
  if (bumper) {
    ++p->qa.collisions;
    p->state = "CONTACT BUMPER";
    if ((motion.linear >= 0 && wb_touch_sensor_get_value(p->dev.bumper_front)) ||
        (motion.linear <= 0 && wb_touch_sensor_get_value(p->dev.bumper_rear)))
      motion = (Motion){0, 0};
  }
  if (hit) {
    p->state = source_name(hit->source);
    if (p->drive == EXERCISE && p->world == DEPTH_LAB && p->exercise_phase == 1) {
      if (p->lane == 0)
        p->qa.front_stop |= hit->source == FRONT_HIT;
      if (p->lane == 1)
        p->qa.stick_stop |= hit->source == FRONT_HIT;
    }
    if (p->drive == EXERCISE && p->world == DEPTH_LAB && p->exercise_phase == 2 && p->lane == 0)
      p->qa.rear_stop |= hit->source == REAR_HIT;
    motion = (Motion){0, 0};
  }
  if (p->tick < 12)
    motion = (Motion){0, 0};
  wb_motor_set_velocity(p->dev.left, (motion.linear - motion.angular * WHEEL_TRACK * 0.5) / WHEEL_RADIUS);
  wb_motor_set_velocity(p->dev.right, (motion.linear + motion.angular * WHEEL_TRACK * 0.5) / WHEEL_RADIUS);
  wb_led_set(p->dev.beacon, p->alarm ? (p->tick / 12) % 2 ? 3 : 0 : hit || bumper ? 2 : 1);
}

static void color(WbDeviceTag d, int rgb) { wb_display_set_color(d, rgb); }

static void text(WbDeviceTag d, int rgb, const char *value, int x, int y) {
  color(d, rgb);
  wb_display_draw_text(d, value, x, y);
}

static void depth_panel(WbDeviceTag display, WbDeviceTag sensor, int left, int top, int size) {
  unsigned char pixels[100 * 100 * 3];
  const float *depth = wb_range_finder_get_range_image(sensor);
  const int width = wb_range_finder_get_width(sensor), height = wb_range_finder_get_height(sensor);
  const double limit = wb_range_finder_get_max_range(sensor);
  for (int y = 0; y < size; ++y) {
    for (int x = 0; x < size; ++x) {
      const float d = depth[(y * height / size) * width + x * width / size];
      unsigned char *px = &pixels[3 * (y * size + x)];
      const double t = isfinite(d) ? clamp(d / limit, 0, 1) : 1;
      px[0] = (unsigned char)(16 + (1 - t) * (1 - t) * 205);
      px[1] = (unsigned char)(30 + sin((1 - t) * PI) * 150 + (1 - t) * 35);
      px[2] = (unsigned char)(45 + sin((1 - t) * PI) * 143);
    }
  }
  WbImageRef im = wb_display_image_new(display, size, size, pixels, WB_IMAGE_RGB);
  wb_display_image_paste(display, im, left, top, false);
  wb_display_image_delete(display, im);
}

static void distance_label(char *out, size_t length, const char *name, double value) {
  if (isfinite(value))
    snprintf(out, length, "%s %.2f m", name, value);
  else
    snprintf(out, length, "%s --", name);
}

static void draw_panel(const Patrol *p) {
  const WbDeviceTag display = p->dev.panel;
  const int ink = 0xdce9ee, dim = 0x8ba6b5, green = 0x52dcc1, amber = 0xffc566;
  char line[144];
  color(display, 0x10202b);
  wb_display_fill_rectangle(display, 0, 0, 416, 230);
  wb_display_set_font(display, "Arial", 12, true);
  text(display, ink, "ARGUS  /  SENSOR PANEL", 12, 8);
  text(display, p->alarm ? 0xff6e4a : green, mode_name(p->drive), 307, 8);
  text(display, dim, "LIDAR  360 deg", 12, 33);
  text(display, dim, "FRONT 100x100", 155, 33);
  text(display, dim, "REAR 8x8", 286, 33);
  color(display, 0x253e4a);
  wb_display_fill_rectangle(display, 12, 51, 124, 100);
  for (int r = 12; r < 48; r += 12) {
    color(display, 0x405863);
    wb_display_draw_oval(display, 74, 101, r, r);
  }
  color(display, green);
  for (int i = 0; i < p->scan.count; ++i) {
    const Hit *h = &p->scan.points[i];
    if (h->source == LIDAR_HIT && fabs(h->x) <= 4.0 && fabs(h->y) <= 5.0)
      wb_display_draw_pixel(display, 74 - (int)(12 * h->y), 101 - (int)(12 * h->x));
  }
  color(display, ink);
  wb_display_fill_rectangle(display, 71, 98, 7, 7);
  wb_display_draw_line(display, 74, 91, 74, 100);
  depth_panel(display, p->dev.front, 155, 51, 100);
  depth_panel(display, p->dev.rear, 286, 51, 100);
  distance_label(line, sizeof(line), "NEAREST", p->scan.lidar_min);
  text(display, ink, line, 12, 157);
  distance_label(line, sizeof(line), "LOW", p->scan.front_min);
  text(display, ink, line, 155, 157);
  distance_label(line, sizeof(line), "LOW", p->scan.rear_min);
  text(display, ink, line, 286, 157);
  snprintf(line, sizeof(line), "%s  |  %.2f m/s  |  %s", p->state, p->speed,
           p->video.patrol_enabled ? "REC" : "REC OFF");
  text(display, p->alarm ? 0xff6e4a : amber, line, 12, 178);
  text(display, dim, p->world == PATROL ? "A Patrol  M Manual  B Block  I Visitor  C Ack" :
       "G Exercise  M Manual  B Target  1/2/3 Depth lanes", 12, 198);
  text(display, dim, "Arrows Drive   Space Stop   T Export   V Record", 12, 214);
}

static void verify_camera(Patrol *p) {
  const double elapsed = p->now - 10.35;
  static const double angles[] = {0.55, PI / 2, PI - 0.13, -PI + 0.13, -PI / 2};
  const int view = (int)floor(elapsed / 0.56);
  if (view < 0 || view >= (int)(sizeof(angles) / sizeof(angles[0])))
    return;
  const double bearing = p->pose.yaw + angles[view];
  set_node_position(p->dev.camera_probe, p->pose.x + 2.0 * cos(bearing),
                    p->pose.y + 2.0 * sin(bearing), 0);
  if (elapsed - 0.56 * view < 0.23)
    return;
  static const int expected[] = {0, 1, 2, 2, 3};
  const WbDeviceTag camera = p->dev.rgb[expected[view]];
  const int count = wb_camera_recognition_get_number_of_objects(camera);
  const WbCameraRecognitionObject *objects = wb_camera_recognition_get_objects(camera);
  for (int i = 0; i < count; ++i) {
    if (strcmp(objects[i].model, "camera_probe") == 0 && objects[i].size_on_image[1] > 8)
      p->qa.camera_views |= 1u << view;
  }
}

static bool verify(Patrol *p) {
  if (!p->verify)
    return false;
  const double *truth = wb_supervisor_node_get_position(p->dev.robot);
  p->qa.max_motion = fmax(p->qa.max_motion, hypot(truth[0] - p->qa.start_x, truth[1] - p->qa.start_y));
  if (p->odom_ready)
    p->qa.max_truth_error = fmax(p->qa.max_truth_error, hypot(truth[0] - p->pose.x, truth[1] - p->pose.y));
  p->qa.rotation_total += fabs(wrap_angle(p->pose.yaw - p->qa.previous_yaw));
  p->qa.previous_yaw = p->pose.yaw;
  if (p->world == PATROL && p->goal == 0 && p->block_active && fabs(truth[0] + 1.25) < 0.52) {
    p->qa.have_detour = true;
    p->qa.detour = fmax(p->qa.detour, fabs(truth[1] + 3.80));
  }
  if (p->world != PATROL && p->tick == 12) {
    dump_sensors(p);
    apply_keys(p, KEY_EXERCISE);
  }
  if (p->world == LIDAR_LAB && p->now >= 10.35)
    verify_camera(p);
  if (p->world == DEPTH_LAB && p->now >= 14.2 && p->lane == 0) {
    dump_sensors(p);
    reset_lane(p, 1);
  }
  if (p->world == PATROL && p->alarm && p->now - p->last_alarm > 4.2) {
    show_actor(p, false);
    p->alarm = false;
  }
  const double limit = p->world == PATROL ? (p->verify == 2 ? 180 : 58) : p->world == LIDAR_LAB ? 13.3 : 18.8;
  if (p->now < limit)
    return false;
  if (p->io) {
    char screenshot[FILE_PATH_SIZE + 48];
    snprintf(screenshot, sizeof(screenshot), "%s/lab_view.jpg", p->output);
    wb_supervisor_export_image(screenshot, 92);
  }
  const bool sensors = wb_lidar_get_horizontal_resolution(p->dev.lidar) == 720 &&
      wb_range_finder_get_width(p->dev.front) == 100 && wb_range_finder_get_height(p->dev.front) == 100 &&
      wb_range_finder_get_width(p->dev.rear) == 8 && wb_range_finder_get_height(p->dev.rear) == 8 &&
      wb_camera_get_width(p->dev.rgb[0]) == 480 && wb_camera_get_fov(p->dev.rgb[0]) > 1.8;
  bool success = sensors && p->qa.collisions == 0 && p->io;
  if (p->world == LIDAR_LAB)
    success &= fabs(p->qa.initial_lidar - 1.0) < 0.075 && fabs(p->qa.blue_range - hypot(2, 1)) < 0.12 &&
        fabs(p->qa.teal_range - hypot(3, 1.4)) < 0.14 && p->qa.rotation_total >= 2 * PI && p->qa.camera_views == 31;
  else if (p->world == DEPTH_LAB)
    success &= p->qa.front_stop && p->qa.rear_stop && p->qa.stick_stop && isfinite(p->qa.front_min) &&
        isfinite(p->qa.rear_min) && p->qa.max_motion > 0.4;
  else
    success &= p->checkpoints >= (p->verify == 2 ? 8 : 2) && p->incident == 1 && p->qa.authorized_seen > 0 &&
        p->qa.have_detour && p->qa.detour > 0.82 &&
        p->qa.detour_plans > 0 && p->qa.max_truth_error < 1.2;
  printf("[ARGUS VERIFY] %s scene=%d sensor=%d lidar=%.3f right=%.3f left=%.3f front=%.3f rear=%.3f "
         "front_stop=%d rear_stop=%d stick_stop=%d rotation=%.3f movement=%.3f collisions=%d detour=%.3f detour_plans=%d "
         "checkpoints=%d alerts=%d authorized=%d camera_views=0x%x odom_error=%.3f "
         "pose=(%.2f,%.2f,%.2f) goal=%d state=%s\n",
         success ? "PASS" : "FAIL", p->world, sensors, p->qa.initial_lidar, p->qa.blue_range, p->qa.teal_range,
         p->qa.front_min, p->qa.rear_min, p->qa.front_stop, p->qa.rear_stop, p->qa.stick_stop,
         p->qa.rotation_total, p->qa.max_motion,
         p->qa.collisions, p->qa.detour, p->qa.detour_plans, p->checkpoints, p->incident, p->qa.authorized_seen,
         p->qa.camera_views, p->qa.max_truth_error,
         p->pose.x, p->pose.y, p->pose.yaw, p->goal, p->state);
  return success ? (p->verify = 0, true) : (p->verify = -1, true);
}

int main(int argc, char **argv) {
  wb_robot_init();
  if (argc > 1 && strcmp(argv[1], "operator") == 0)
    return run_dispatch();
  static Patrol p;
  p.world = argc > 1 && strcmp(argv[1], "lidar") == 0 ? LIDAR_LAB :
            argc > 1 && strcmp(argv[1], "depth") == 0 ? DEPTH_LAB : PATROL;
  p.drive = p.world == PATROL ? AUTO : MANUAL;
  p.state = "STARTING";
  p.armed = true;
  const char *verification = getenv("ARGUS_VERIFY");
  p.verify = verification ? atoi(verification) : 0;
  p.step = (int)wb_robot_get_basic_time_step();
  p.dev = devices();
  const double *start = wb_supervisor_node_get_position(p.dev.robot);
  p.pose = (Pose){start[0], start[1], 0};
  p.qa.start_x = start[0];
  p.qa.start_y = start[1];
  scan_clear(&p.scan);
  enable_devices(&p);
  p.io = prepare_output(&p);
  if (p.io)
    printf("ARGUS | %s | outputs: %s\n", mode_name(p.drive), p.output);
  else
    fprintf(stderr, "ARGUS: cannot create output directory; live operation remains available.\n");
  printf("Click the 3D view. Arrows drive; Space stops; A patrol; G exercise; T export.\n");
  while (wb_robot_step(p.step) != -1) {
    ++p.tick;
    p.now = wb_robot_get_time();
    update_odometry(&p);
    if (p.tick % 4 == 0)
      update_scans(&p);
    if (p.tick >= 12) {
      update_scenario(&p);
      if (p.tick % 5 == 0)
        update_recognition(&p);
      if (p.tick % 10 == 0 && p.io && (p.world == PATROL || p.video.patrol_enabled))
        video_update(&p.video, p.dev.rgb[0], p.now);
      const unsigned keys = read_keyboard();
      apply_keys(&p, keys);
      drive_robot(&p, keys);
      if (p.tick % 8 == 0)
        draw_panel(&p);
      if (p.verify && p.now >= p.next_status) {
        printf("[trace %.1f] pose=(%.2f,%.2f,%.2f) state=%s plan=%d front=%.2f rear=%.2f\n",
               p.now, p.pose.x, p.pose.y, p.pose.yaw, p.state, p.route.count, p.scan.front_min, p.scan.rear_min);
        p.next_status = p.now + 4;
      }
      if (verify(&p)) {
        video_finish(&p.video);
        fflush(stdout);
        wb_supervisor_simulation_quit(p.verify < 0 ? 1 : 0);
        wb_robot_step(p.step);
        wb_robot_cleanup();
        return p.verify < 0 ? EXIT_FAILURE : EXIT_SUCCESS;
      }
    }
  }
  video_finish(&p.video);
  wb_robot_cleanup();
  return EXIT_SUCCESS;
}
