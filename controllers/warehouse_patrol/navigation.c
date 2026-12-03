#include "patrol.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

double clamp(double v, double lo, double hi) {
  return fmax(lo, fmin(v, hi));
}

double wrap_angle(double radians) {
  return remainder(radians, 2 * PI);
}

void scan_clear(Scan *scan) {
  scan->count = 0;
  scan->lidar_min = scan->front_min = scan->rear_min = INFINITY;
}

static void add_hit(Scan *scan, double x, double y, double z, HitSource source) {
  if (scan->count < MAX_HITS)
    scan->points[scan->count++] = (Hit){(float)x, (float)y, (float)z, source};
}

static double ray_angle(int i, int size) {
  return PI - (i + 0.5) * 2 * PI / size;
}

static bool mast_sector(double angle) {
  return fabs(angle) > PI - 0.043;
}

void scan_lidar(Scan *scan, const float *ranges, int size, double max_range) {
  for (int i = 0; i < size; ++i) {
    const double angle = ray_angle(i, size);
    const double range = ranges[i];
    if (!isfinite(range) || range <= 0.10 || range >= max_range || mast_sector(angle))
      continue;
    add_hit(scan, range * cos(angle), range * sin(angle), 0.363, LIDAR_HIT);
    scan->lidar_min = fmin(scan->lidar_min, range);
  }
}

void scan_depth(Scan *scan, const float *image, int width, int height, double fov, HitSource source) {
  const bool front = source == FRONT_HIT;
  const int stride = front ? 2 : 1;
  const double pitch = front ? 0.32 : 0.35;
  const double height_m = front ? 0.249 : 0.207;
  const double tangent_x = tan(fov * 0.5);
  const double tangent_y = tangent_x * height / width;
  const double sin_pitch = sin(pitch), cos_pitch = cos(pitch);
  for (int row = 0; row < height; row += stride) {
    for (int col = 0; col < width; col += stride) {
      const double d = image[row * width + col];
      if (!isfinite(d) || d <= 0.04)
        continue;
      const double y = (1 - 2 * (col + 0.5) / width) * d * tangent_x;
      const double z_ray = (1 - 2 * (row + 0.5) / height) * d * tangent_y;
      const double z = height_m + z_ray * cos_pitch - d * sin_pitch;
      if (z < 0.028 || z > 0.48)
        continue;
      const double x = 0.329 + d * cos_pitch + z_ray * sin_pitch;
      add_hit(scan, front ? x : -x, front ? y : -y, z, source);
      if (fabs(y) < 0.38) {
        double *minimum = front ? &scan->front_min : &scan->rear_min;
        *minimum = fmin(*minimum, x - HALF_LENGTH);
      }
    }
  }
}

int map_index(Point p) {
  const int x = (int)floor(p.x / GRID_RESOLUTION + GRID_WIDTH / 2);
  const int y = (int)floor(p.y / GRID_RESOLUTION + GRID_HEIGHT / 2);
  return x >= 0 && x < GRID_WIDTH && y >= 0 && y < GRID_HEIGHT ? y * GRID_WIDTH + x : -1;
}

Point map_point(int index) {
  return (Point){(index % GRID_WIDTH + 0.5 - GRID_WIDTH / 2) * GRID_RESOLUTION,
                 (index / GRID_WIDTH + 0.5 - GRID_HEIGHT / 2) * GRID_RESOLUTION};
}

static void trace_free(Map *map, Point origin, double end_x, double end_y) {
  const double dx = end_x - origin.x, dy = end_y - origin.y;
  const int count = (int)ceil(hypot(dx, dy) / (GRID_RESOLUTION * 0.8));
  for (int i = 0; i < count; ++i) {
    const double t = (double)i / count;
    const int cell = map_index((Point){origin.x + t * dx, origin.y + t * dy});
    if (cell >= 0)
      map->free_stamp[cell] = map->ray_stamp;
  }
}

void map_integrate(Map *map, Pose pose, const Scan *scan, const float *ranges, int size, double range, double time) {
  ++map->ray_stamp;
  for (int i = 0; i < size; i += 2) {
    const double angle = ray_angle(i, size);
    if (mast_sector(angle))
      continue;
    const double heading = angle + pose.yaw;
    const bool hit = isfinite(ranges[i]) && ranges[i] > 0.10 && ranges[i] < range;
    const double length = hit ? ranges[i] : range;
    const double dx = cos(heading), dy = sin(heading);
    if (hit) {
      const int cell = map_index((Point){pose.x + length * dx, pose.y + length * dy});
      if (cell >= 0)
        map->hit_stamp[cell] = map->ray_stamp;
    }
    const double free_length = fmax(0, length - 0.12);
    trace_free(map, (Point){pose.x, pose.y}, pose.x + free_length * dx, pose.y + free_length * dy);
  }
  const double c = cos(pose.yaw), s = sin(pose.yaw);
  for (int i = 0; i < scan->count; ++i) {
    const Hit *p = &scan->points[i];
    if (p->source == LIDAR_HIT || p->z > 0.32 || hypot(p->x, p->y) < 0.38)
      continue;
    const int cell = map_index((Point){pose.x + p->x * c - p->y * s, pose.y + p->x * s + p->y * c});
    if (cell >= 0)
      map->low_until[cell] = time + 4;
  }
  for (int i = 0; i < GRID_COUNT; ++i) {
    if (map->hit_stamp[i] == map->ray_stamp) {
      map->observed[i] = 1;
      map->lidar[i] = (int8_t)clamp(map->lidar[i] + 6, -4, 12);
    } else if (map->free_stamp[i] == map->ray_stamp) {
      map->observed[i] = 1;
      map->lidar[i] = (int8_t)clamp(map->lidar[i] - 2, -4, 12);
    }
  }
}

void map_inflate(Map *map, double time, double walls_x, double walls_y) {
  memset(map->inflated, 0, sizeof(map->inflated));
  for (int i = 0; i < GRID_COUNT; ++i) {
    const Point p = map_point(i);
    if (fabs(p.x) >= walls_x - 0.44 || fabs(p.y) >= walls_y - 0.44)
      map->inflated[i] = 1;
    if (map->lidar[i] < 3 && map->low_until[i] <= time)
      continue;
    for (int dy = -3; dy <= 3; ++dy) {
      for (int dx = -3; dx <= 3; ++dx) {
        const int x = i % GRID_WIDTH + dx, y = i / GRID_WIDTH + dy;
        if (dx * dx + dy * dy <= 8 && x >= 0 && x < GRID_WIDTH && y >= 0 && y < GRID_HEIGHT)
          map->inflated[y * GRID_WIDTH + x] = 1;
      }
    }
  }
}

typedef struct { int cell; float priority; } Entry;
typedef struct { Entry entries[GRID_COUNT * 8]; int size; } Heap;

static void push(Heap *heap, Entry entry) {
  int i = heap->size++;
  while (i > 0) {
    const int parent = (i - 1) / 2;
    if (heap->entries[parent].priority <= entry.priority)
      break;
    heap->entries[i] = heap->entries[parent];
    i = parent;
  }
  heap->entries[i] = entry;
}

static Entry pop(Heap *heap) {
  const Entry first = heap->entries[0];
  const Entry last = heap->entries[--heap->size];
  int i = 0;
  while (i * 2 + 1 < heap->size) {
    int child = i * 2 + 1;
    if (child + 1 < heap->size && heap->entries[child + 1].priority < heap->entries[child].priority)
      ++child;
    if (last.priority <= heap->entries[child].priority)
      break;
    heap->entries[i] = heap->entries[child];
    i = child;
  }
  heap->entries[i] = last;
  return first;
}

static bool segment_clear(const Map *map, Point a, Point b) {
  const double dx = b.x - a.x, dy = b.y - a.y;
  const int n = (int)ceil(hypot(dx, dy) / (GRID_RESOLUTION * 0.45));
  for (int i = 1; i <= n; ++i) {
    const double t = (double)i / n;
    const int cell = map_index((Point){a.x + t * dx, a.y + t * dy});
    if (cell < 0 || map->inflated[cell])
      return false;
  }
  return true;
}

bool plan_route(const Map *map, Pose pose, Point target, Route *route) {
  const int start = map_index((Point){pose.x, pose.y});
  const int goal = map_index(target);
  route->count = route->next = 0;
  if (start < 0 || goal < 0 || map->inflated[goal])
    return false;
  if (segment_clear(map, (Point){pose.x, pose.y}, target)) {
    route->nodes[route->count++] = target;
    return true;
  }
  Heap *heap = malloc(sizeof(*heap));
  if (!heap)
    return false;
  heap->size = 0;
  float cost[GRID_COUNT];
  int parent[GRID_COUNT];
  uint8_t visited[GRID_COUNT] = {0};
  for (int i = 0; i < GRID_COUNT; ++i) {
    parent[i] = -1;
    cost[i] = INFINITY;
  }
  const Point goal_point = map_point(goal);
  cost[start] = 0;
  push(heap, (Entry){start, 0});
  while (heap->size) {
    const int current = pop(heap).cell;
    if (visited[current])
      continue;
    if (current == goal)
      break;
    visited[current] = 1;
    const int cx = current % GRID_WIDTH, cy = current / GRID_WIDTH;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int nx = cx + dx, ny = cy + dy;
        if ((dx == 0 && dy == 0) || nx < 0 || ny < 0 || nx >= GRID_WIDTH || ny >= GRID_HEIGHT)
          continue;
        const int next = ny * GRID_WIDTH + nx;
        if (visited[next] || map->inflated[next])
          continue;
        if (dx && dy && (map->inflated[cy * GRID_WIDTH + nx] || map->inflated[ny * GRID_WIDTH + cx]))
          continue;
        const float move = dx && dy ? 1.4142f : 1.0f;
        const float new_cost = cost[current] + move + (map->observed[next] ? 0 : 0.30f);
        if (new_cost >= cost[next])
          continue;
        cost[next] = new_cost;
        parent[next] = current;
        const Point p = map_point(next);
        push(heap, (Entry){next, new_cost + (float)(hypot(p.x - goal_point.x, p.y - goal_point.y) / GRID_RESOLUTION)});
      }
    }
  }
  free(heap);
  if (parent[goal] < 0)
    return false;
  for (int cell = goal; cell != start; cell = parent[cell])
    route->nodes[route->count++] = cell == goal ? target : map_point(cell);
  for (int left = 0, right = route->count - 1; left < right; ++left, --right) {
    const Point swap = route->nodes[left];
    route->nodes[left] = route->nodes[right];
    route->nodes[right] = swap;
  }
  return true;
}

Motion follow_route(const Map *map, Pose pose, Route *route) {
  if (!route->count)
    return (Motion){0, 0};
  const Point here = {pose.x, pose.y};
  while (route->next + 1 < route->count) {
    const Point next = route->nodes[route->next + 1];
    const Point current = route->nodes[route->next];
    if (hypot(current.x - pose.x, current.y - pose.y) > 0.175 &&
        (hypot(next.x - pose.x, next.y - pose.y) > 1.45 || !segment_clear(map, here, next)))
      break;
    ++route->next;
  }
  const Point target = route->nodes[route->next];
  const double error = wrap_angle(atan2(target.y - pose.y, target.x - pose.x) - pose.yaw);
  const double distance = hypot(target.x - pose.x, target.y - pose.y);
  return (Motion){fabs(error) > 0.68 ? 0 : clamp(distance * 1.3, 0.09, 0.57) * cos(error),
                  clamp(2.45 * error, -1.35, 1.35)};
}

const Hit *motion_obstacle(const Scan *scan, Motion motion) {
  const double v = motion.linear, w = motion.angular;
  if (fabs(v) < 0.015 && fabs(w) < 0.03)
    return NULL;
  const double reach = 0.13 + fabs(v) * 0.38 + v * v / 2.8;
  for (int i = 0; i < scan->count; ++i) {
    const Hit *p = &scan->points[i];
    if (fabs(v) < 0.045) {
      if (hypot(p->x, p->y) < BODY_RADIUS + 0.015)
        return p;
      continue;
    }
    const double signed_x = copysign(1.0, v) * p->x;
    if (signed_x > 0.08 && signed_x < HALF_LENGTH + reach && fabs(p->y) < HALF_WIDTH + 0.055)
      return p;
    const double turn = w * 0.30;
    const double dx = p->x - v * 0.30, dy = p->y - v * w * 0.045;
    const double lx = cos(turn) * dx + sin(turn) * dy;
    const double ly = -sin(turn) * dx + cos(turn) * dy;
    if (fabs(lx) < HALF_LENGTH + 0.025 && fabs(ly) < HALF_WIDTH + 0.035)
      return p;
  }
  return NULL;
}
