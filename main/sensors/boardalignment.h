#pragma once

#include "drivers/sensor.h"

void applySensorAlignment(float *dest, const float *src, sensor_align_e rotation);
