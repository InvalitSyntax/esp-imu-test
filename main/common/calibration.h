#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "common/maths.h"
#include "common/time_utils.h"
#include "common/vector.h"

typedef enum {
    ZERO_CALIBRATION_NONE = 0,
    ZERO_CALIBRATION_IN_PROGRESS,
    ZERO_CALIBRATION_DONE,
    ZERO_CALIBRATION_FAIL,
} zeroCalibrationState_e;

typedef struct {
    zeroCalibrationState_e state;
    timeMs_t               startTimeMs;
    timeMs_t               windowSizeMs;
    bool                   allowFailure;
    unsigned               sampleCount;
    float                  stdDevThreshold;
    bool                   motionDetectedFlag; /* true if window just restarted due to motion */
} zeroCalibrationParams_t;

typedef struct {
    float   accumulatedValue;
    stdev_t stdDev;
} zeroCalibrationValue_t;

typedef struct {
    zeroCalibrationParams_t params;
    zeroCalibrationValue_t  val[3];
} zeroCalibrationVector_t;

void zeroCalibrationStartV(zeroCalibrationVector_t *s, timeMs_t windowMs, float threshold, bool allowFailure);
bool zeroCalibrationIsCompleteV(const zeroCalibrationVector_t *s);
bool zeroCalibrationIsSuccessfulV(const zeroCalibrationVector_t *s);
void zeroCalibrationAddValueV(zeroCalibrationVector_t *s, const fpVector3_t *v);
void zeroCalibrationGetZeroV(const zeroCalibrationVector_t *s, fpVector3_t *v);
bool zeroCalibrationConsumeMotionFlagV(zeroCalibrationVector_t *s);
