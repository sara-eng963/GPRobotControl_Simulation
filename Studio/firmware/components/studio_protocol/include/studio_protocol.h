#pragma once

#include <stdbool.h>
void studio_dispatch(const char *line);
void studio_set_realtime_output(bool (*enqueue)(const char *));
