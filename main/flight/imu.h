#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "common/axis.h"
#include "common/quaternion.h"
#include "common/time_utils.h"
#include "common/vector.h"

typedef struct attitudeEulerDeg_s {
    float roll;
    float pitch;
    float yaw;
} attitudeEulerDeg_t;

typedef struct imuConfig_s {
    uint16_t dcm_kp_acc; /* Mahony proportional accel gain (x 10000), e.g. 5000 = 0.50 */
    uint16_t dcm_ki_acc; /* Mahony integral accel gain (x 10000), e.g. 50 = 0.005 */
} imuConfig_t;

typedef struct imuStateSnapshot_s {
    attitudeEulerDeg_t attitude;
    fpQuaternion_t     orientation;
    fpVector3_t        accSensorG;
    fpVector3_t        gyroSensorDps;
    bool               calibrated;
    bool               stationary;
} imuStateSnapshot_t;

extern fpQuaternion_t orientation;
extern attitudeEulerDeg_t attitude;
extern float rMat[3][3];

void imuInit(const imuConfig_t *cfg);
void imuResetOrientation(void);
void imuUpdateAttitude(timeUs_t currentTimeUs);
void imuGetStateSnapshot(imuStateSnapshot_t *out);
