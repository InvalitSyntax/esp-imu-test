#include "common/maths.h"

void devClear(stdev_t *dev)
{
    dev->m_n = 0;
    dev->m_oldM = 0.0f;
    dev->m_newM = 0.0f;
    dev->m_oldS = 0.0f;
    dev->m_newS = 0.0f;
}

void devPush(stdev_t *dev, float x)
{
    dev->m_n++;
    if (dev->m_n == 1) {
        dev->m_oldM = dev->m_newM = x;
        dev->m_oldS = 0.0f;
    } else {
        dev->m_newM = dev->m_oldM + (x - dev->m_oldM) / (float)dev->m_n;
        dev->m_newS = dev->m_oldS + (x - dev->m_oldM) * (x - dev->m_newM);
        dev->m_oldM = dev->m_newM;
        dev->m_oldS = dev->m_newS;
    }
}

float devVariance(const stdev_t *dev)
{
    return (dev->m_n > 1) ? (dev->m_newS / (float)(dev->m_n - 1)) : 0.0f;
}

float devStandardDeviation(const stdev_t *dev)
{
    return sqrtf(devVariance(dev));
}

float gaussian(float x, float mu, float sigma)
{
    const float d = x - mu;
    return expf(-(d * d) / (2.0f * sigma * sigma));
}

float bellCurve(float x, float curveWidth)
{
    return gaussian(x, 0.0f, curveWidth);
}
