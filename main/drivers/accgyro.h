#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "common/axis.h"
#include "drivers/bus_i2c.h"
#include "drivers/sensor.h"

typedef struct gyroDev_s {
    busDevice_t               *busDev;
    sensorGyroInitFuncPtr      initFn;
    sensorGyroReadFuncPtr      readFn;
    sensorGyroTempFuncPtr      temperatureFn;
    sensorGyroIntStatusFuncPtr intStatusFn;
    float                      scale;                /* deg/s per LSB */
    float                      gyroADCRaw[XYZ_AXIS_COUNT];
    float                      gyroZero[XYZ_AXIS_COUNT];
    uint32_t                   sampleRateIntervalUs; /* actual sampling period in us */
    sensor_align_e             gyroAlign;
} gyroDev_t;

typedef struct accDev_s {
    busDevice_t          *busDev;
    sensorAccInitFuncPtr  initFn;
    sensorAccReadFuncPtr  readFn;
    float                 acc_1G;                    /* LSB per 1g */
    float                 ADCRaw[XYZ_AXIS_COUNT];
    sensor_align_e        accAlign;
} accDev_t;
