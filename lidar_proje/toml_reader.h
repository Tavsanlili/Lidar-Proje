#ifndef TOML_READER_H
#define TOML_READER_H

#include "geometry.h"

int read_toml_and_convert_to_points(const char* filename, Point* points, int maxPoints);

#endif