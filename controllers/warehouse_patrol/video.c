#include "video.h"

#include <webots/camera.h>
#include <stdlib.h>
#include <string.h>

static void fourcc(FILE *f, const char code[4]) {
  fwrite(code, 1, 4, f);
}

static void u16(FILE *f, uint16_t n) {
  fputc(n & 255, f);
  fputc(n >> 8, f);
}

static void u32(FILE *f, uint32_t n) {
  u16(f, (uint16_t)n);
  u16(f, (uint16_t)(n >> 16));
}

static long placeholder(FILE *f) {
  const long pos = ftell(f);
  u32(f, 0);
  return pos;
}

static void replace(FILE *f, long position, uint32_t value) {
  const long end = ftell(f);
  fseek(f, position, SEEK_SET);
  u32(f, value);
  fseek(f, end, SEEK_SET);
}

static void list_size(FILE *f, long pos) {
  replace(f, pos, (uint32_t)(ftell(f) - pos - 4));
}

static bool avi_open(Avi *avi, const char *filename, int width, int height) {
  FILE *f = fopen(filename, "wb");
  if (!f) {
    fprintf(stderr, "Cannot open video: %s\n", filename);
    return false;
  }
  avi->file = f;
  avi->count = 0;
  fourcc(f, "RIFF");
  avi->riff_size = placeholder(f);
  fourcc(f, "AVI ");
  fourcc(f, "LIST");
  const long header = placeholder(f);
  fourcc(f, "hdrl");
  fourcc(f, "avih"); u32(f, 56);
  u32(f, 160000); u32(f, 0); u32(f, 0); u32(f, 0x10);
  avi->total_frames = placeholder(f);
  u32(f, 0); u32(f, 1); u32(f, 0); u32(f, width); u32(f, height);
  for (int i = 0; i < 4; ++i)
    u32(f, 0);
  fourcc(f, "LIST");
  const long stream = placeholder(f);
  fourcc(f, "strl");
  fourcc(f, "strh"); u32(f, 56); fourcc(f, "vids"); fourcc(f, "MJPG");
  u32(f, 0); u16(f, 0); u16(f, 0); u32(f, 0);
  u32(f, 4); u32(f, 25); u32(f, 0);
  avi->stream_length = placeholder(f);
  u32(f, 0); u32(f, UINT32_MAX); u32(f, 0);
  u16(f, 0); u16(f, 0); u16(f, (uint16_t)width); u16(f, (uint16_t)height);
  fourcc(f, "strf"); u32(f, 40);
  u32(f, 40); u32(f, width); u32(f, height); u16(f, 1); u16(f, 24);
  fourcc(f, "MJPG"); u32(f, width * height * 3);
  for (int i = 0; i < 4; ++i)
    u32(f, 0);
  list_size(f, stream);
  list_size(f, header);
  fourcc(f, "LIST");
  avi->movie_size = placeholder(f);
  avi->movie_start = ftell(f);
  fourcc(f, "movi");
  return true;
}

static void avi_append(Avi *avi, const Jpeg *frame) {
  FILE *f = avi->file;
  if (!f || !frame->length || avi->count >= MAX_AVI_FRAMES)
    return;
  const int i = avi->count++;
  avi->offsets[i] = (uint32_t)(ftell(f) - avi->movie_start);
  avi->lengths[i] = (uint32_t)frame->length;
  fourcc(f, "00dc"); u32(f, avi->lengths[i]);
  fwrite(frame->data, 1, frame->length, f);
  if (frame->length & 1)
    fputc(0, f);
  list_size(f, avi->movie_size);
  list_size(f, avi->riff_size);
  replace(f, avi->total_frames, avi->count);
  replace(f, avi->stream_length, avi->count);
  fflush(f);
}

static void avi_close(Avi *avi) {
  FILE *f = avi->file;
  if (!f)
    return;
  fourcc(f, "idx1"); u32(f, 16 * avi->count);
  for (int i = 0; i < avi->count; ++i) {
    fourcc(f, "00dc"); u32(f, 0x10);
    u32(f, avi->offsets[i]); u32(f, avi->lengths[i]);
  }
  list_size(f, avi->riff_size);
  fclose(f);
  avi->file = NULL;
}

bool video_init(Video *video, const char *directory, int width, int height, bool enabled) {
  if (snprintf(video->directory, sizeof(video->directory), "%s", directory) >= (int)sizeof(video->directory) ||
      snprintf(video->scratch, sizeof(video->scratch), "%s/_current_frame.jpg", directory) >= (int)sizeof(video->scratch))
    return false;
  video->width = width;
  video->height = height;
  video->patrol_enabled = enabled;
  return true;
}

static Jpeg capture(int camera, const char *scratch) {
  Jpeg result = {0};
  if (wb_camera_save_image(camera, scratch, 79) != 0)
    return result;
  FILE *f = fopen(scratch, "rb");
  if (!f)
    return result;
  fseek(f, 0, SEEK_END);
  const long size = ftell(f);
  if (size > 0 && size < 16 * 1024 * 1024) {
    unsigned char *data = malloc((size_t)size);
    if (data) {
      rewind(f);
      if (fread(data, 1, (size_t)size, f) == (size_t)size)
        result = (Jpeg){data, (size_t)size};
      else
        free(data);
    }
  }
  fclose(f);
  remove(scratch);
  return result;
}

void video_update(Video *video, int camera, double now) {
  const Jpeg frame = capture(camera, video->scratch);
  if (!frame.length)
    return;
  free(video->history[video->head].data);
  video->history[video->head] = frame;
  video->head = (video->head + 1) % PRE_FRAMES;
  if (video->stored < PRE_FRAMES)
    ++video->stored;
  if (video->patrol_enabled) {
    if (!video->patrol.file) {
      char filename[FILE_PATH_SIZE + 48];
      snprintf(filename, sizeof(filename), "%s/patrol_%03d.avi", video->directory, ++video->segment);
      if (!avi_open(&video->patrol, filename, video->width, video->height))
        video->patrol_enabled = false;
    }
    avi_append(&video->patrol, &frame);
    if (video->patrol.count >= 375)
      avi_close(&video->patrol);
  }
  if (video->alert.file) {
    avi_append(&video->alert, &frame);
    if (now >= video->alert_until)
      avi_close(&video->alert);
  }
}

void video_start_alert(Video *video, int incident, double now) {
  avi_close(&video->alert);
  char filename[FILE_PATH_SIZE + 48];
  snprintf(filename, sizeof(filename), "%s/alert_%03d.avi", video->directory, incident);
  if (!avi_open(&video->alert, filename, video->width, video->height))
    return;
  const int first = (video->head + PRE_FRAMES - video->stored) % PRE_FRAMES;
  for (int i = 0; i < video->stored; ++i)
    avi_append(&video->alert, &video->history[(first + i) % PRE_FRAMES]);
  video->alert_until = now + 4;
}

void video_set_patrol(Video *video, bool enabled) {
  if (!enabled)
    avi_close(&video->patrol);
  video->patrol_enabled = enabled;
}

void video_finish(Video *video) {
  avi_close(&video->patrol);
  avi_close(&video->alert);
  for (int i = 0; i < PRE_FRAMES; ++i)
    free(video->history[i].data);
}
