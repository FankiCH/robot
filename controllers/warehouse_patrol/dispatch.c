#include "dispatch.h"

#include <webots/emitter.h>
#include <webots/receiver.h>
#include <webots/robot.h>

#include <direct.h>
#include <process.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define ARGUS_ALERT 0x41524731u
#define MAX_PHOTO (512 * 1024)

typedef struct {
  uint32_t magic, image_size;
  int32_t incident;
  double time, x, y;
} Alert;

bool project_directory(char directory[FILE_PATH_SIZE]) {
  const char *world = wb_robot_get_world_path();
  if (!world || snprintf(directory, FILE_PATH_SIZE, "%s", world) >= FILE_PATH_SIZE)
    return false;
  for (char *s = directory; *s; ++s) {
    if (*s == '\\')
      *s = '/';
  }
  char *slash = strrchr(directory, '/');
  if (!slash)
    return false;
  *slash = '\0';
  slash = strrchr(directory, '/');
  if (!slash)
    return false;
  *slash = '\0';
  return true;
}

bool output_directory(const char *category, char output[FILE_PATH_SIZE]) {
  char root[FILE_PATH_SIZE];
  if (!project_directory(root) || strlen(root) + sizeof("/recordings") > sizeof(root))
    return false;
  strcat(root, "/recordings");
  _mkdir(root);
  const time_t clock_time = time(NULL);
  char time_string[32];
  strftime(time_string, sizeof(time_string), "%Y%m%d_%H%M%S", localtime(&clock_time));
  return snprintf(output, FILE_PATH_SIZE, "%s/%s_%s_%d", root, category, time_string, _getpid()) < FILE_PATH_SIZE &&
      _mkdir(output) == 0;
}

bool dispatch_alert(WbDeviceTag radio, const char *jpeg, int incident, double now, double x, double y) {
  unsigned char *packet = malloc(sizeof(Alert) + MAX_PHOTO);
  if (!packet)
    return false;
  size_t image_size = 0;
  FILE *f = fopen(jpeg, "rb");
  if (f) {
    image_size = fread(packet + sizeof(Alert), 1, MAX_PHOTO, f);
    if (ferror(f) || fgetc(f) != EOF)
      image_size = 0;
    fclose(f);
  }
  Alert header;
  memset(&header, 0, sizeof(header));
  header.magic = ARGUS_ALERT;
  header.image_size = (uint32_t)image_size;
  header.incident = incident;
  header.time = now;
  header.x = x;
  header.y = y;
  memcpy(packet, &header, sizeof(header));
  const bool sent = wb_emitter_send(radio, packet, (int)(sizeof(Alert) + image_size));
  free(packet);
  return sent;
}

static void receive_alert(WbDeviceTag radio, const char *directory) {
  const unsigned char *data = wb_receiver_get_data(radio);
  const int size = wb_receiver_get_data_size(radio);
  if (size < (int)sizeof(Alert))
    return;
  Alert alert;
  memcpy(&alert, data, sizeof(alert));
  if (alert.magic != ARGUS_ALERT || alert.incident <= 0 || alert.image_size != (uint32_t)(size - sizeof(Alert)))
    return;
  printf("[OPERATOR] alert %03d received at %.2f s: zone (%.2f, %.2f); JPEG %u bytes.\n",
         alert.incident, alert.time, alert.x, alert.y, alert.image_size);
  fflush(stdout);
  if (!*directory)
    return;
  char filename[FILE_PATH_SIZE + 48];
  snprintf(filename, sizeof(filename), "%s/received_%03d.jpg", directory, alert.incident);
  bool saved = false;
  if (alert.image_size) {
    FILE *f = fopen(filename, "wb");
    if (f) {
      saved = fwrite(data + sizeof(alert), 1, alert.image_size, f) == alert.image_size;
      fclose(f);
    }
  }
  snprintf(filename, sizeof(filename), "%s/received.csv", directory);
  FILE *log = fopen(filename, "a");
  if (log) {
    fseek(log, 0, SEEK_END);
    if (ftell(log) == 0)
      fprintf(log, "event,time_s,actor_x_m,actor_y_m,image\n");
    fprintf(log, "%d,%.3f,%.3f,%.3f,", alert.incident, alert.time, alert.x, alert.y);
    if (saved)
      fprintf(log, "received_%03d.jpg", alert.incident);
    fputc('\n', log);
    fclose(log);
  }
}

int run_dispatch(void) {
  const WbDeviceTag radio = wb_robot_get_device("alarm_receiver");
  const int step = (int)wb_robot_get_basic_time_step();
  wb_receiver_enable(radio, step);
  char directory[FILE_PATH_SIZE] = "";
  if (!output_directory("operator", directory))
    directory[0] = '\0';
  while (wb_robot_step(step) != -1) {
    while (wb_receiver_get_queue_length(radio)) {
      receive_alert(radio, directory);
      wb_receiver_next_packet(radio);
    }
  }
  wb_robot_cleanup();
  return EXIT_SUCCESS;
}
