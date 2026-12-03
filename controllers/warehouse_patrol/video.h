#ifndef VIDEO_H
#define VIDEO_H

#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>

#define FILE_PATH_SIZE 1024
#define PRE_FRAMES 19
#define MAX_AVI_FRAMES 420

typedef struct { unsigned char *data; size_t length; } Jpeg;

typedef struct {
  FILE *file;
  long riff_size, movie_size, movie_start, total_frames, stream_length;
  int count;
  uint32_t offsets[MAX_AVI_FRAMES], lengths[MAX_AVI_FRAMES];
} Avi;

typedef struct {
  Jpeg history[PRE_FRAMES];
  int head, stored, width, height;
  Avi patrol, alert;
  bool patrol_enabled;
  int segment;
  double alert_until;
  char directory[FILE_PATH_SIZE], scratch[FILE_PATH_SIZE];
} Video;

bool video_init(Video *video, const char *directory, int width, int height, bool enabled);
void video_update(Video *video, int camera, double now);
void video_start_alert(Video *video, int incident, double now);
void video_set_patrol(Video *video, bool enabled);
void video_finish(Video *video);

#endif
