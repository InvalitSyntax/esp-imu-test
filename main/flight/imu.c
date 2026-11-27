#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "common/maths.h"
#include "common/quaternion.h"
#include "common/vector.h"
#include "flight/imu.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"

static const char *TAG = "imu";

/* INAV constants from src/main/flight/imu.c */
#define SPIN_RATE_LIMIT_DPS     20.0f
#define MAX_ACC_NEARNESS        0.20f  /* 20% G deviation soft-accepted via Gaussian bellCurve */
#define FAST_GAIN_WINDOW_MS     3000U  /* 10x Kp on startup/reset for instant horizon convergence */

fpQuaternion_t orientation = { .q0 = 1.0f, .q1 = 0.0f, .q2 = 0.0f, .q3 = 0.0f };
attitudeEulerDeg_t attitude = { 0 };
float rMat[3][3];

typedef struct {
    float dcm_kp_acc;
    float dcm_ki_acc;
    float dcm_i_limit;
} imuRuntimeConfig_t;

static imuRuntimeConfig_t s_rtCfg;
static fpVector3_t s_gyroDriftEstimate = { .v = { 0.0f, 0.0f, 0.0f } };
static timeUs_t s_prevUpdateUs = 0;
static timeMs_t s_fastGainStartMs = 0;
static portMUX_TYPE s_stateLock = portMUX_INITIALIZER_UNLOCKED;

static void imuComputeRotationMatrix(void)
{
    const float q1q1 = orientation.q1 * orientation.q1;
    const float q2q2 = orientation.q2 * orientation.q2;
    const float q3q3 = orientation.q3 * orientation.q3;

    const float q0q1 = orientation.q0 * orientation.q1;
    const float q0q2 = orientation.q0 * orientation.q2;
    const float q0q3 = orientation.q0 * orientation.q3;
    const float q1q2 = orientation.q1 * orientation.q2;
    const float q1q3 = orientation.q1 * orientation.q3;
    const float q2q3 = orientation.q2 * orientation.q3;

    rMat[0][0] = 1.0f - 2.0f * q2q2 - 2.0f * q3q3;
    rMat[0][1] = 2.0f * (q1q2 - q0q3);
    rMat[0][2] = 2.0f * (q1q3 + q0q2);

    rMat[1][0] = 2.0f * (q1q2 + q0q3);
    rMat[1][1] = 1.0f - 2.0f * q1q1 - 2.0f * q3q3;
    rMat[1][2] = 2.0f * (q2q3 - q0q1);

    rMat[2][0] = 2.0f * (q1q3 - q0q2);
    rMat[2][1] = 2.0f * (q2q3 + q0q1);
    rMat[2][2] = 1.0f - 2.0f * q1q1 - 2.0f * q2q2;
}

static bool imuValidateQuaternion(const fpQuaternion_t *quat)
{
    const float check = fabsf(quat->q0) + fabsf(quat->q1) + fabsf(quat->q2) + fabsf(quat->q3);
    if (isnan(check) || isinf(check)) {
        return false;
    }

    const float normSq = quaternionNormSquared(quat);
    return (normSq > (1.0f - 1e-3f)) && (normSq < (1.0f + 1e-3f));
}

static void imuResetOrientationFromAcc(const fpVector3_t *accBF)
{
    const float accNorm = vectorNorm(accBF);
    orientation.q0 = accBF->z + accNorm;
    orientation.q1 = accBF->y;
    orientation.q2 = -accBF->x;
    orientation.q3 = 0.0f;
    quaternionNormalize(&orientation, &orientation);
}

static void imuCheckAndResetOrientationQuaternion(const fpQuaternion_t *prevQuat, const fpVector3_t *accBF)
{
    if (imuValidateQuaternion(&orientation)) {
        return;
    }

    if (imuValidateQuaternion(prevQuat)) {
        orientation = *prevQuat;
        ESP_LOGW(TAG, "AHRS quaternion fault: restored last known good state");
    } else {
        imuResetOrientationFromAcc(accBF);
        ESP_LOGW(TAG, "AHRS quaternion fault: reset from accelerometer");
    }
}

static float imuGetPGainScaleFactor(void)
{
    if ((timeMillis() - s_fastGainStartMs) < FAST_GAIN_WINDOW_MS) {
        return 10.0f;
    }
    return 1.0f;
}

static float imuCalculateAccelerometerWeightNearness(const fpVector3_t *accG)
{
    /* INAV smooth Gaussian weight centered at 1.0g with width MAX_ACC_NEARNESS */
    const float accMag = vectorNorm(accG);
    return bellCurve(accMag - 1.0f, MAX_ACC_NEARNESS);
}

static void imuMahonyAHRSUpdate(float dt, const fpVector3_t *gyroRad, const fpVector3_t *accG, float accWeightScaler)
{
    /* INAV Opt 5: snapshot prevOrientation every 100 cycles for fault recovery */
    static uint8_t snapshotCounter = 0;
    static fpQuaternion_t prevOrientation = { .q0 = 1.0f, .q1 = 0.0f, .q2 = 0.0f, .q3 = 0.0f };
    if (++snapshotCounter >= 100) {
        snapshotCounter = 0;
        prevOrientation = orientation;
    }

    fpVector3_t vRotation = *gyroRad;
    const float spinRateSq = vectorNormSquared(&vRotation);

    /* Accelerometer gravity horizon correction */
    if (accG != NULL && vectorNormSquared(accG) > 0.0025f && accWeightScaler > 0.0f) {
        fpVector3_t vEstGravity, vAcc, vErr;

        /* INAV Opt 1: third row of rMat is unit gravity rotated EF -> BF */
        vEstGravity.x = rMat[2][0];
        vEstGravity.y = rMat[2][1];
        vEstGravity.z = rMat[2][2];

        vectorNormalize(&vAcc, accG);
        vectorCrossProduct(&vErr, &vAcc, &vEstGravity);

        /* Integral feedback with spin-rate guard (INAV SPIN_RATE_LIMIT) */
        if (s_rtCfg.dcm_ki_acc > 0.0f) {
            if (spinRateSq < sq(DEGREES_TO_RADIANS(SPIN_RATE_LIMIT_DPS))) {
                fpVector3_t vTmp;
                vectorScale(&vTmp, &vErr, s_rtCfg.dcm_ki_acc * accWeightScaler * dt);
                vectorAdd(&s_gyroDriftEstimate, &s_gyroDriftEstimate, &vTmp);
            }
        }

        /* Proportional feedback */
        vectorScale(&vErr, &vErr, s_rtCfg.dcm_kp_acc * accWeightScaler);
        vectorAdd(&vRotation, &vRotation, &vErr);
    }

    /* Anti-windup clamp (INAV Opt 4) */
    const float iLimit = s_rtCfg.dcm_i_limit;
    s_gyroDriftEstimate.x = constrainf(s_gyroDriftEstimate.x, -iLimit, iLimit);
    s_gyroDriftEstimate.y = constrainf(s_gyroDriftEstimate.y, -iLimit, iLimit);
    s_gyroDriftEstimate.z = constrainf(s_gyroDriftEstimate.z, -iLimit, iLimit);

    vectorAdd(&vRotation, &vRotation, &s_gyroDriftEstimate);

    /* Exact exponential-map quaternion integration with Taylor fallback (INAV Opt 2) */
    fpVector3_t vTheta;
    fpQuaternion_t deltaQ;
    vectorScale(&vTheta, &vRotation, 0.5f * dt);
    quaternionInitFromVector(&deltaQ, &vTheta);
    const float thetaMagSq = vectorNormSquared(&vTheta);

    if (thetaMagSq >= 1e-20f) {
        if (thetaMagSq * thetaMagSq < 24.0e-6f) {
            quaternionScale(&deltaQ, &deltaQ, 1.0f - thetaMagSq / 6.0f);
            deltaQ.q0 = 1.0f - thetaMagSq / 2.0f;
        } else {
            const float thetaMag = sqrtf(thetaMagSq);
            quaternionScale(&deltaQ, &deltaQ, sinf(thetaMag) / thetaMag);
            deltaQ.q0 = cosf(thetaMag);
        }

        quaternionMultiply(&orientation, &orientation, &deltaQ);

        /* First-order Newton renormalization (INAV Opt 3) */
        const float normSq = quaternionNormSquared(&orientation);
        const float scale = (3.0f - normSq) * 0.5f;
        orientation.q0 *= scale;
        orientation.q1 *= scale;
        orientation.q2 *= scale;
        orientation.q3 *= scale;
    }

    imuCheckAndResetOrientationQuaternion(&prevOrientation, accG);
    imuComputeRotationMatrix();
}

static void imuUpdateEulerAngles(void)
{
    /* Matches HW-661 CW270_DEG convention verified in visualizer.html */
    attitude.pitch = RADIANS_TO_DEGREES(atan2f(rMat[2][1], rMat[2][2]));
    attitude.roll  = RADIANS_TO_DEGREES(asinf(constrainf(-rMat[2][0], -1.0f, 1.0f)));
    attitude.yaw   = RADIANS_TO_DEGREES(atan2f(rMat[1][0], rMat[0][0]));
}

void imuInit(const imuConfig_t *cfg)
{
    s_rtCfg.dcm_kp_acc = (float)cfg->dcm_kp_acc / 10000.0f;
    s_rtCfg.dcm_ki_acc = (float)cfg->dcm_ki_acc / 10000.0f;
    s_rtCfg.dcm_i_limit = DEGREES_TO_RADIANS(2.0f) * s_rtCfg.dcm_kp_acc;

    imuResetOrientation();
}

void imuResetOrientation(void)
{
    taskENTER_CRITICAL(&s_stateLock);
    quaternionInitUnit(&orientation);
    vectorZero(&s_gyroDriftEstimate);
    imuComputeRotationMatrix();
    attitude.roll = 0.0f;
    attitude.pitch = 0.0f;
    attitude.yaw = 0.0f;
    s_prevUpdateUs = 0;
    s_fastGainStartMs = timeMillis();
    taskEXIT_CRITICAL(&s_stateLock);
}

void imuUpdateAttitude(timeUs_t currentTimeUs)
{
    if (!gyroIsCalibrationComplete()) {
        s_prevUpdateUs = currentTimeUs;
        return;
    }

    if (s_prevUpdateUs == 0) {
        s_prevUpdateUs = currentTimeUs;
        return;
    }

    const timeUs_t deltaUs = currentTimeUs - s_prevUpdateUs;
    s_prevUpdateUs = currentTimeUs;

    float dt = US2S(deltaUs);
    if (dt <= 0.0f || dt > 0.05f) {
        dt = US2S(gyro.targetLooptimeUs);
    }

    fpVector3_t accSensorG;
    accGetSensorAccelG(&accSensorG);
    gyroApplyStaticZupt(&accSensorG);

    fpVector3_t gyroRad, accBF;
    gyroGetMeasuredRotationRate(&gyroRad);
    accGetMeasuredAccelG(&accBF);

    const float accWeight = imuGetPGainScaleFactor() * imuCalculateAccelerometerWeightNearness(&accBF);

    taskENTER_CRITICAL(&s_stateLock);
    imuMahonyAHRSUpdate(dt, &gyroRad, &accBF, accWeight);
    imuUpdateEulerAngles();
    taskEXIT_CRITICAL(&s_stateLock);
}

void imuGetStateSnapshot(imuStateSnapshot_t *out)
{
    taskENTER_CRITICAL(&s_stateLock);
    out->attitude = attitude;
    out->orientation = orientation;
    out->accSensorG.x = acc.accSensorG[X];
    out->accSensorG.y = acc.accSensorG[Y];
    out->accSensorG.z = acc.accSensorG[Z];
    out->gyroSensorDps.x = gyro.gyroSensorFiltered[X];
    out->gyroSensorDps.y = gyro.gyroSensorFiltered[Y];
    out->gyroSensorDps.z = gyro.gyroSensorFiltered[Z];
    out->calibrated = gyroIsCalibrationComplete();
    out->stationary = gyro.isStationary;
    taskEXIT_CRITICAL(&s_stateLock);
}
