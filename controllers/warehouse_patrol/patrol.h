#ifndef PATROL_H
#define PATROL_H

#include <stdbool.h>
#include <stdint.h>

#define PI 3.14159265358979323846
#define GRID_WIDTH 96
#define GRID_HEIGHT 72
#define GRID_COUNT (GRID_WIDTH * GRID_HEIGHT)
#define GRID_RESOLUTION 0.18
#define MAX_HITS 3500
#define WHEEL_RADIUS 0.10
#define WHEEL_TRACK 0.464
#define HALF_LENGTH 0.32
#define HALF_WIDTH 0.265
#define BODY_RADIUS 0.416

typedef struct { double x, y; } Point;
typedef struct { double x, y, yaw; } Pose;
typedef struct { double linear, angular; } Motion;

typedef enum { LIDAR_HIT, FRONT_HIT, REAR_HIT } HitSource;
typedef struct { float x, y, z; HitSource source; } Hit;
typedef struct {
  Hit points[MAX_HITS];
  int count;
  double lidar_min;
  double front_min;
  double rear_min;
} Scan;

typedef struct {
  int8_t lidar[GRID_COUNT];
  uint8_t observed[GRID_COUNT];
  uint8_t inflated[GRID_COUNT];
  double low_until[GRID_COUNT];
  unsigned ray_stamp;
  unsigned free_stamp[GRID_COUNT];
  unsigned hit_stamp[GRID_COUNT];
} Map;

typedef struct { Point nodes[GRID_COUNT]; int count; int next; } Route;

double clamp(double v, double lo, double hi);
double wrap_angle(double radians);
void scan_clear(Scan *scan);
void scan_lidar(Scan *scan, const float *ranges, int size, double max_range);
void scan_depth(Scan *scan, const float *image, int width, int height, double fov, HitSource source);
void map_integrate(Map *map, Pose pose, const Scan *scan, const float *ranges, int size, double range, double time);
void map_inflate(Map *map, double time, double walls_x, double walls_y);
bool plan_route(const Map *map, Pose pose, Point target, Route *route);
Motion follow_route(const Map *map, Pose pose, Route *route);
const Hit *motion_obstacle(const Scan *scan, Motion motion);
int map_index(Point p);
Point map_point(int index);

#endif
