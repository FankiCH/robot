#ifndef DISPATCH_H
#define DISPATCH_H

#include "video.h"

#include <webots/types.h>

bool project_directory(char directory[FILE_PATH_SIZE]);
bool output_directory(const char *category, char output[FILE_PATH_SIZE]);
bool dispatch_alert(WbDeviceTag radio, const char *jpeg, int incident, double now, double x, double y);
int run_dispatch(void);

#endif
