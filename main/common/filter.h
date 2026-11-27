#pragma once

#include <stdint.h>

typedef struct pt1Filter_s {
    float state;
    float RC;
    float dT;
    float alpha;
} pt1Filter_t;

typedef struct biquadFilter_s {
    float b0, b1, b2, a1, a2;
    float x1, x2, y1, y2;
} biquadFilter_t;

typedef union {
    pt1Filter_t pt1;
    biquadFilter_t biquad;
} filter_t;

typedef enum {
    FILTER_LPF = 0,
    FILTER_NOTCH
} biquadFilterType_e;

typedef float (*filterApplyFnPtr)(void *filter, float input);

#define BIQUAD_Q (0.7071067811865475f) /* Butterworth 1/sqrt(2) */

float nullFilterApply(void *filter, float input);

void pt1FilterInit(pt1Filter_t *filter, float f_cut, float dT);
void pt1FilterUpdateCutoff(pt1Filter_t *filter, float f_cut);
float pt1FilterApply(pt1Filter_t *filter, float input);
float pt1FilterApply4(pt1Filter_t *filter, float input, float f_cut, float dT);
void pt1FilterReset(pt1Filter_t *filter, float input);

void biquadFilterInitLPF(biquadFilter_t *filter, uint16_t filterFreq, uint32_t samplingIntervalUs);
void biquadFilterInitNotch(biquadFilter_t *filter, uint32_t samplingIntervalUs, uint16_t filterFreq, uint16_t cutoffHz);
void biquadFilterInit(biquadFilter_t *filter, uint16_t filterFreq, uint32_t samplingIntervalUs, float Q, biquadFilterType_e filterType);
float biquadFilterApply(biquadFilter_t *filter, float input);
float biquadFilterReset(biquadFilter_t *filter, float value);
