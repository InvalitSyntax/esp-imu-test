#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "common/axis.h"
#include "common/vector.h"
#include "drivers/bus_i2c.h"
#include "drivers/sensor.h"

typedef void (*gyroCalEventCallback_t)(const char *eventLine);

typedef struct gyroConfig_s {
    uint16_t       gyroLpfHz;
    uint32_t       calWindowMs;
    float          calStdDevThresholdDps;
    bool           enableStaticZupt;
    sensor_align_e sensorAlign;
} gyroConfig_t;

typedef struct gyro_s {
    bool     initialized;
    uint32_t targetLooptimeUs;
    float    gyroADCf[XYZ_AXIS_COUNT];          /* aligned, filtered [deg/s] */
    float    gyroRaw[XYZ_AXIS_COUNT];           /* aligned, unfiltered [deg/s] */
    float    gyroSensorFiltered[XYZ_AXIS_COUNT];/* sensor-frame filtered [deg/s] for telemetry */
    float    gyroBiasDps[XYZ_AXIS_COUNT];       /* current zero bias in sensor frame [deg/s] */
    bool     isStationary;
} gyro_t;

extern gyro_t gyro;

bool gyroInit(busDevice_t *busDev, const gyroConfig_t *cfg, gyroCalEventCallback_t calCb);
bool gyroUpdate(void);
void gyroApplyStaticZupt(const fpVector3_t *accSensorG);
void gyroGetMeasuredRotationRate(fpVector3_t *measuredRotationRateRad);
void gyroStartCalibration(void);
bool gyroIsCalibrationComplete(void);
bool gyroReadTemperature(int16_t *outTempDeciC);
