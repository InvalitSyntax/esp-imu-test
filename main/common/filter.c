#include <math.h>
#include "common/filter.h"
#include "common/maths.h"

float nullFilterApply(void *filter, float input)
{
    (void)filter;
    return input;
}

void pt1FilterInit(pt1Filter_t *filter, float f_cut, float dT)
{
    filter->state = 0.0f;
    filter->dT = dT;
    pt1FilterUpdateCutoff(filter, f_cut);
}

void pt1FilterUpdateCutoff(pt1Filter_t *filter, float f_cut)
{
    if (f_cut <= 0.0f) {
        filter->RC = 0.0f;
        filter->alpha = 1.0f;
        return;
    }
    filter->RC = 1.0f / (2.0f * M_PIf * f_cut);
    filter->alpha = filter->dT / (filter->RC + filter->dT);
}

float pt1FilterApply(pt1Filter_t *filter, float input)
{
    filter->state = filter->state + filter->alpha * (input - filter->state);
    return filter->state;
}

float pt1FilterApply4(pt1Filter_t *filter, float input, float f_cut, float dT)
{
    if (f_cut <= 0.0f) {
        filter->state = input;
        return input;
    }
    const float RC = 1.0f / (2.0f * M_PIf * f_cut);
    const float alpha = dT / (RC + dT);
    filter->state = filter->state + alpha * (input - filter->state);
    return filter->state;
}

void pt1FilterReset(pt1Filter_t *filter, float input)
{
    filter->state = input;
}

static void biquadFilterSetupPassthrough(biquadFilter_t *filter)
{
    filter->b0 = 1.0f;
    filter->b1 = 0.0f;
    filter->b2 = 0.0f;
    filter->a1 = 0.0f;
    filter->a2 = 0.0f;
}

static float filterGetNotchQ(float centerFreq, float cutoffFreq)
{
    const float octaves = log2f(centerFreq / cutoffFreq) * 2.0f;
    return sqrtf(powf(2.0f, octaves)) / (powf(2.0f, octaves) - 1.0f);
}

void biquadFilterInitNotch(biquadFilter_t *filter, uint32_t samplingIntervalUs, uint16_t filterFreq, uint16_t cutoffHz)
{
    const float Q = filterGetNotchQ((float)filterFreq, (float)cutoffHz);
    biquadFilterInit(filter, filterFreq, samplingIntervalUs, Q, FILTER_NOTCH);
}

void biquadFilterInitLPF(biquadFilter_t *filter, uint16_t filterFreq, uint32_t samplingIntervalUs)
{
    biquadFilterInit(filter, filterFreq, samplingIntervalUs, BIQUAD_Q, FILTER_LPF);
}

void biquadFilterInit(biquadFilter_t *filter, uint16_t filterFreq, uint32_t samplingIntervalUs, float Q, biquadFilterType_e filterType)
{
    if (filterFreq > 0 && samplingIntervalUs > 0 && filterFreq < (1000000U / samplingIntervalUs / 2U)) {
        const float sampleRate = 1.0f / ((float)samplingIntervalUs * 1e-6f);
        const float omega = 2.0f * M_PIf * ((float)filterFreq) / sampleRate;
        const float sn = sinf(omega);
        const float cs = cosf(omega);
        const float alpha = sn / (2.0f * Q);

        float b0, b1, b2;
        switch (filterType) {
            case FILTER_LPF:
                b0 = (1.0f - cs) * 0.5f;
                b1 = 1.0f - cs;
                b2 = (1.0f - cs) * 0.5f;
                break;
            case FILTER_NOTCH:
                b0 = 1.0f;
                b1 = -2.0f * cs;
                b2 = 1.0f;
                break;
            default:
                biquadFilterSetupPassthrough(filter);
                return;
        }
        const float a0 = 1.0f + alpha;
        const float a1 = -2.0f * cs;
        const float a2 = 1.0f - alpha;

        filter->b0 = b0 / a0;
        filter->b1 = b1 / a0;
        filter->b2 = b2 / a0;
        filter->a1 = a1 / a0;
        filter->a2 = a2 / a0;
    } else {
        biquadFilterSetupPassthrough(filter);
    }

    filter->x1 = 0.0f;
    filter->x2 = 0.0f;
    filter->y1 = 0.0f;
    filter->y2 = 0.0f;
}

float biquadFilterApply(biquadFilter_t *filter, float input)
{
    /* Direct Form II Transposed (INAV standard) */
    const float result = filter->b0 * input + filter->x1;
    filter->x1 = filter->b1 * input - filter->a1 * result + filter->x2;
    filter->x2 = filter->b2 * input - filter->a2 * result;
    return result;
}

float biquadFilterReset(biquadFilter_t *filter, float value)
{
    filter->x1 = value - (value * filter->b0);
    filter->x2 = (filter->b2 - filter->a2) * value;
    return value;
}
