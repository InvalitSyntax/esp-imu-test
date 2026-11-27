#include "common/calibration.h"

void zeroCalibrationStartV(zeroCalibrationVector_t *s, timeMs_t windowMs, float threshold, bool allowFailure)
{
    s->params.state = ZERO_CALIBRATION_IN_PROGRESS;
    s->params.startTimeMs = 0;
    s->params.windowSizeMs = windowMs;
    s->params.stdDevThreshold = threshold;
    s->params.allowFailure = allowFailure;
    s->params.sampleCount = 0;
    s->params.motionDetectedFlag = false;

    for (int i = 0; i < 3; i++) {
        s->val[i].accumulatedValue = 0.0f;
        devClear(&s->val[i].stdDev);
    }
}

bool zeroCalibrationIsCompleteV(const zeroCalibrationVector_t *s)
{
    return s->params.state != ZERO_CALIBRATION_IN_PROGRESS;
}

bool zeroCalibrationIsSuccessfulV(const zeroCalibrationVector_t *s)
{
    return s->params.state == ZERO_CALIBRATION_DONE;
}

bool zeroCalibrationConsumeMotionFlagV(zeroCalibrationVector_t *s)
{
    const bool flag = s->params.motionDetectedFlag;
    s->params.motionDetectedFlag = false;
    return flag;
}

void zeroCalibrationAddValueV(zeroCalibrationVector_t *s, const fpVector3_t *v)
{
    if (s->params.state != ZERO_CALIBRATION_IN_PROGRESS) {
        return;
    }

    const timeMs_t nowMs = timeMillis();
    if (s->params.startTimeMs == 0) {
        s->params.startTimeMs = nowMs;
    }

    for (int i = 0; i < 3; i++) {
        s->val[i].accumulatedValue += v->v[i];
        devPush(&s->val[i].stdDev, v->v[i]);
    }
    s->params.sampleCount++;

    if ((nowMs - s->params.startTimeMs) >= s->params.windowSizeMs && s->params.sampleCount > 1) {
        bool needRecalibration = false;

        for (int i = 0; i < 3 && !needRecalibration; i++) {
            const float stddev = devStandardDeviation(&s->val[i].stdDev);
            if (stddev > s->params.stdDevThreshold) {
                needRecalibration = true;
            }
        }

        if (needRecalibration) {
            if (!s->params.allowFailure) {
                /* Deviation too high (motion detected) - restart window, matching INAV */
                s->params.startTimeMs = nowMs;
                s->params.sampleCount = 0;
                s->params.motionDetectedFlag = true;
                for (int i = 0; i < 3; i++) {
                    s->val[i].accumulatedValue = 0.0f;
                    devClear(&s->val[i].stdDev);
                }
            } else {
                s->params.state = ZERO_CALIBRATION_FAIL;
            }
        } else {
            for (int i = 0; i < 3; i++) {
                s->val[i].accumulatedValue /= (float)s->params.sampleCount;
            }
            s->params.state = ZERO_CALIBRATION_DONE;
        }
    }
}

void zeroCalibrationGetZeroV(const zeroCalibrationVector_t *s, fpVector3_t *v)
{
    if (s->params.state != ZERO_CALIBRATION_DONE) {
        vectorZero(v);
    } else {
        v->v[0] = s->val[0].accumulatedValue;
        v->v[1] = s->val[1].accumulatedValue;
        v->v[2] = s->val[2].accumulatedValue;
    }
}
