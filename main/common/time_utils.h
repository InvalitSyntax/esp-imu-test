#pragma once

#include <stdint.h>
#include "esp_timer.h"

typedef uint32_t timeMs_t;
typedef uint64_t timeUs_t;

#define US2S(us)  ((float)(us) * 1e-6f)
#define MS2S(ms)  ((float)(ms) * 1e-3f)

static inline timeUs_t timeMicros(void)
{
    return (timeUs_t)esp_timer_get_time();
}

static inline timeMs_t timeMillis(void)
{
    return (timeMs_t)(esp_timer_get_time() / 1000ULL);
}
