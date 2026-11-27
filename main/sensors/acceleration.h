#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "common/axis.h"
#include "common/vector.h"
#include "drivers/bus_i2c.h"
#include "drivers/sensor.h"

typedef struct accConfig_s {
    uint16_t       accLpfHz;
    sensor_align_e sensorAlign;
} accConfig_t;

typedef struct acc_s {
    bool  initialized;
    float accADCf[XYZ_AXIS_COUNT];    /* aligned, filtered [g] */
    float accSensorG[XYZ_AXIS_COUNT]; /* unaligned sensor-frame [g] for telemetry */
} acc_t;

extern acc_t acc;

bool accInit(busDevice_t *busDev, const accConfig_t *cfg, uint32_t sampleIntervalUs);
bool accUpdate(void);
void accGetMeasuredAccelG(fpVector3_t *outAccG);
void accGetSensorAccelG(fpVector3_t *outAccG);
