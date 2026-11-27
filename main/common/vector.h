#pragma once

#include <math.h>
#include "common/maths.h"

typedef union {
    float v[3];
    struct {
        float x, y, z;
    };
} fpVector3_t;

static inline void vectorZero(fpVector3_t *v)
{
    v->x = 0.0f;
    v->y = 0.0f;
    v->z = 0.0f;
}

static inline float vectorNormSquared(const fpVector3_t *v)
{
    return sq(v->x) + sq(v->y) + sq(v->z);
}

static inline float vectorNorm(const fpVector3_t *v)
{
    return sqrtf(vectorNormSquared(v));
}

static inline fpVector3_t *vectorNormalize(fpVector3_t *result, const fpVector3_t *v)
{
    const float length = vectorNorm(v);
    if (length > 0.0f) {
        const float inv = 1.0f / length;
        result->x = v->x * inv;
        result->y = v->y * inv;
        result->z = v->z * inv;
    } else {
        vectorZero(result);
    }
    return result;
}

static inline fpVector3_t *vectorCrossProduct(fpVector3_t *result, const fpVector3_t *a, const fpVector3_t *b)
{
    fpVector3_t ab;
    ab.x = a->y * b->z - a->z * b->y;
    ab.y = a->z * b->x - a->x * b->z;
    ab.z = a->x * b->y - a->y * b->x;
    *result = ab;
    return result;
}

static inline fpVector3_t *vectorAdd(fpVector3_t *result, const fpVector3_t *a, const fpVector3_t *b)
{
    fpVector3_t ab;
    ab.x = a->x + b->x;
    ab.y = a->y + b->y;
    ab.z = a->z + b->z;
    *result = ab;
    return result;
}

static inline fpVector3_t *vectorSub(fpVector3_t *result, const fpVector3_t *a, const fpVector3_t *b)
{
    fpVector3_t ab;
    ab.x = a->x - b->x;
    ab.y = a->y - b->y;
    ab.z = a->z - b->z;
    *result = ab;
    return result;
}

static inline fpVector3_t *vectorScale(fpVector3_t *result, const fpVector3_t *a, float b)
{
    fpVector3_t ab;
    ab.x = a->x * b;
    ab.y = a->y * b;
    ab.z = a->z * b;
    *result = ab;
    return result;
}
