#include <stdio.h>
#include <string.h>
#include <math.h>
#include "esp_log.h"
#include "common/calibration.h"
#include "common/filter.h"
#include "common/maths.h"
#include "drivers/accgyro.h"
#include "drivers/accgyro_lsm6ds3.h"
#include "sensors/boardalignment.h"
#include "sensors/gyro.h"

static const char *TAG = "gyro";

gyro_t gyro;

static gyroDev_t s_gyroDev;
static gyroConfig_t s_gyroCfg;
static zeroCalibrationVector_t s_gyroCal;
static pt1Filter_t s_gyroLpf[XYZ_AXIS_COUNT];
static pt1Filter_t s_gyroSensorLpf[XYZ_AXIS_COUNT];
static gyroCalEventCallback_t s_calCallback = NULL;

static void emitCalEvent(const char *msg)
{
    ESP_LOGI(TAG, "%s", msg);
    if (s_calCallback != NULL) {
        s_calCallback(msg);
    }
}

static void gyroInitFilters(void)
{
    const float dT = US2S(gyro.targetLooptimeUs);
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        pt1FilterInit(&s_gyroLpf[axis], (float)s_gyroCfg.gyroLpfHz, dT);
        pt1FilterInit(&s_gyroSensorLpf[axis], (float)s_gyroCfg.gyroLpfHz, dT);
    }
}

void gyroStartCalibration(void)
{
    if (!gyro.initialized) {
        return;
    }

    const float thresholdAdc = s_gyroCfg.calStdDevThresholdDps / s_gyroDev.scale;
    zeroCalibrationStartV(&s_gyroCal, s_gyroCfg.calWindowMs, thresholdAdc, false);

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        pt1FilterReset(&s_gyroLpf[axis], 0.0f);
        pt1FilterReset(&s_gyroSensorLpf[axis], 0.0f);
        gyro.gyroADCf[axis] = 0.0f;
        gyro.gyroRaw[axis] = 0.0f;
        gyro.gyroSensorFiltered[axis] = 0.0f;
    }

    emitCalEvent("[CALIB] Калибровка гироскопа... Держите плату неподвижно!");
}

bool gyroIsCalibrationComplete(void)
{
    if (!gyro.initialized) {
        return true;
    }
    return zeroCalibrationIsCompleteV(&s_gyroCal) && zeroCalibrationIsSuccessfulV(&s_gyroCal);
}

bool gyroInit(busDevice_t *busDev, const gyroConfig_t *cfg, gyroCalEventCallback_t calCb)
{
    memset(&gyro, 0, sizeof(gyro));
    memset(&s_gyroDev, 0, sizeof(s_gyroDev));
    s_gyroCfg = *cfg;
    s_calCallback = calCb;

    if (!lsm6ds3GyroDetect(&s_gyroDev, busDev, cfg->sensorAlign)) {
        gyro.initialized = false;
        return false;
    }

    s_gyroDev.initFn(&s_gyroDev);

    gyro.initialized = true;
    gyro.targetLooptimeUs = s_gyroDev.sampleRateIntervalUs;

    gyroInitFilters();
    gyroStartCalibration();
    return true;
}

static void performGyroCalibration(void)
{
    fpVector3_t sample = {
        .v = { s_gyroDev.gyroADCRaw[X], s_gyroDev.gyroADCRaw[Y], s_gyroDev.gyroADCRaw[Z] }
    };

    zeroCalibrationAddValueV(&s_gyroCal, &sample);

    if (zeroCalibrationConsumeMotionFlagV(&s_gyroCal)) {
        emitCalEvent("[CALIB] Движение обнаружено! Повтор калибровки...");
    }

    if (zeroCalibrationIsCompleteV(&s_gyroCal)) {
        fpVector3_t zeroAdc;
        zeroCalibrationGetZeroV(&s_gyroCal, &zeroAdc);

        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            s_gyroDev.gyroZero[axis] = zeroAdc.v[axis];
            gyro.gyroBiasDps[axis] = zeroAdc.v[axis] * s_gyroDev.scale;
        }

        char msg[128];
        snprintf(msg, sizeof(msg),
                 "[CALIB] Успех! Bias (dps): X=%.2f, Y=%.2f, Z=%.2f",
                 gyro.gyroBiasDps[X], gyro.gyroBiasDps[Y], gyro.gyroBiasDps[Z]);
        emitCalEvent(msg);
    }
}

bool gyroUpdate(void)
{
    if (!gyro.initialized) {
        return false;
    }

    if (!s_gyroDev.readFn(&s_gyroDev)) {
        return false;
    }

    if (!zeroCalibrationIsCompleteV(&s_gyroCal)) {
        performGyroCalibration();
        gyro.gyroADCf[X] = 0.0f;
        gyro.gyroADCf[Y] = 0.0f;
        gyro.gyroADCf[Z] = 0.0f;
        return false;
    }

    /* 1. Zero-subtract in sensor frame and convert to deg/s */
    float sensorDps[XYZ_AXIS_COUNT];
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        sensorDps[axis] = (s_gyroDev.gyroADCRaw[axis] - s_gyroDev.gyroZero[axis]) * s_gyroDev.scale;
        gyro.gyroSensorFiltered[axis] = (s_gyroCfg.gyroLpfHz > 0)
            ? pt1FilterApply(&s_gyroSensorLpf[axis], sensorDps[axis])
            : sensorDps[axis];
    }

    /* 2. Apply sensor alignment (INAV boardalignment) */
    float alignedDps[XYZ_AXIS_COUNT];
    applySensorAlignment(alignedDps, sensorDps, s_gyroDev.gyroAlign);

    /* 3. Apply PT1 LPF in aligned body frame */
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        gyro.gyroRaw[axis] = alignedDps[axis];
        gyro.gyroADCf[axis] = (s_gyroCfg.gyroLpfHz > 0)
            ? pt1FilterApply(&s_gyroLpf[axis], alignedDps[axis])
            : alignedDps[axis];
    }

    return true;
}

void gyroApplyStaticZupt(const fpVector3_t *accSensorG)
{
    gyro.isStationary = false;
    if (!s_gyroCfg.enableStaticZupt || !gyroIsCalibrationComplete()) {
        return;
    }

    const float accelMag = vectorNorm(accSensorG);
    const float gyroMagRad = sqrtf(
        sq(DEGREES_TO_RADIANS(gyro.gyroADCf[X])) +
        sq(DEGREES_TO_RADIANS(gyro.gyroADCf[Y])) +
        sq(DEGREES_TO_RADIANS(gyro.gyroADCf[Z]))
    );

    /* Confirmed static rest: |acc| within 3.5% of 1g and filtered gyro < ~0.85 dps */
    if (fabsf(accelMag - 1.0f) < 0.035f && gyroMagRad < 0.015f) {
        gyro.isStationary = true;

        /* Slow thermal bias tracking in raw sensor ADC units */
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            const float rawErrAdc = s_gyroDev.gyroADCRaw[axis] - s_gyroDev.gyroZero[axis];
            s_gyroDev.gyroZero[axis] += rawErrAdc * 0.0003f;
            gyro.gyroBiasDps[axis] = s_gyroDev.gyroZero[axis] * s_gyroDev.scale;
            gyro.gyroADCf[axis] = 0.0f;
        }
    }
}

void gyroGetMeasuredRotationRate(fpVector3_t *measuredRotationRateRad)
{
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        measuredRotationRateRad->v[axis] = DEGREES_TO_RADIANS(gyro.gyroADCf[axis]);
    }
}

bool gyroReadTemperature(int16_t *outTempDeciC)
{
    if (!gyro.initialized || s_gyroDev.temperatureFn == NULL) {
        return false;
    }
    return s_gyroDev.temperatureFn(&s_gyroDev, outTempDeciC);
}
