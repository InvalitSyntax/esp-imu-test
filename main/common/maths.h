#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#define M_PIf   3.14159265358979323846f
#define RAD     (M_PIf / 180.0f)

#define DEGREES_TO_RADIANS(angle)       ((angle) * RAD)
#define RADIANS_TO_DEGREES(angle)       ((angle) / RAD)
#define DEGREES_TO_DECIDEGREES(angle)   ((angle) * 10.0f)
#define DECIDEGREES_TO_DEGREES(angle)   ((angle) * 0.1f)
#define DECIDEGREES_TO_RADIANS(angle)   ((angle) * (RAD * 0.1f))
#define RADIANS_TO_DECIDEGREES(angle)   ((angle) * (10.0f / RAD))

#define GRAVITY_CMSS 980.665f

static inline float sq(float x)
{
    return x * x;
}

static inline float constrainf(float amt, float low, float high)
{
    if (amt < low) {
        return low;
    } else if (amt > high) {
        return high;
    }
    return amt;
}

static inline float scaleRangef(float x, float srcMin, float srcMax, float destMin, float destMax)
{
    float a = (destMax - destMin) * (x - srcMin);
    float b = srcMax - srcMin;
    return (a / b) + destMin;
}

/* Welford online variance/standard deviation accumulator (from INAV common/maths) */
typedef struct stdev_s {
    float m_oldM;
    float m_newM;
    float m_oldS;
    float m_newS;
    int m_n;
} stdev_t;

void devClear(stdev_t *dev);
void devPush(stdev_t *dev, float x);
float devVariance(const stdev_t *dev);
float devStandardDeviation(const stdev_t *dev);

float gaussian(float x, float mu, float sigma);
float bellCurve(float x, float curveWidth);
