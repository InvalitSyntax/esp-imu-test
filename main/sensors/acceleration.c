#include <string.h>
#include "common/filter.h"
#include "common/time_utils.h"
#include "drivers/accgyro.h"
#include "drivers/accgyro_lsm6ds3.h"
#include "sensors/acceleration.h"
#include "sensors/boardalignment.h"

acc_t acc;

static accDev_t s_accDev;
static accConfig_t s_accCfg;
static pt1Filter_t s_accLpf[XYZ_AXIS_COUNT];

bool accInit(busDevice_t *busDev, const accConfig_t *cfg, uint32_t sampleIntervalUs)
{
    memset(&acc, 0, sizeof(acc));
    memset(&s_accDev, 0, sizeof(s_accDev));
    s_accCfg = *cfg;

    if (!lsm6ds3AccDetect(&s_accDev, busDev, cfg->sensorAlign)) {
        acc.initialized = false;
        return false;
    }

    s_accDev.initFn(&s_accDev);
    acc.initialized = true;

    const float dT = US2S(sampleIntervalUs);
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        pt1FilterInit(&s_accLpf[axis], (float)s_accCfg.accLpfHz, dT);
    }
    return true;
}

bool accUpdate(void)
{
    if (!acc.initialized) {
        return false;
    }

    if (!s_accDev.readFn(&s_accDev)) {
        return false;
    }

    const float inv1G = 1.0f / s_accDev.acc_1G;
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        acc.accSensorG[axis] = s_accDev.ADCRaw[axis] * inv1G;
    }

    float alignedG[XYZ_AXIS_COUNT];
    applySensorAlignment(alignedG, acc.accSensorG, s_accDev.accAlign);

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        acc.accADCf[axis] = (s_accCfg.accLpfHz > 0)
            ? pt1FilterApply(&s_accLpf[axis], alignedG[axis])
            : alignedG[axis];
    }

    return true;
}

void accGetMeasuredAccelG(fpVector3_t *outAccG)
{
    outAccG->x = acc.accADCf[X];
    outAccG->y = acc.accADCf[Y];
    outAccG->z = acc.accADCf[Z];
}

void accGetSensorAccelG(fpVector3_t *outAccG)
{
    outAccG->x = acc.accSensorG[X];
    outAccG->y = acc.accSensorG[Y];
    outAccG->z = acc.accSensorG[Z];
}
