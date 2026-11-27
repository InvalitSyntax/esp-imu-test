#pragma once

#include <math.h>
#include "common/maths.h"
#include "common/vector.h"

typedef struct {
    float q0, q1, q2, q3;
} fpQuaternion_t;

static inline fpQuaternion_t *quaternionInitUnit(fpQuaternion_t *result)
{
    result->q0 = 1.0f;
    result->q1 = 0.0f;
    result->q2 = 0.0f;
    result->q3 = 0.0f;
    return result;
}

static inline fpQuaternion_t *quaternionInitFromVector(fpQuaternion_t *result, const fpVector3_t *v)
{
    result->q0 = 0.0f;
    result->q1 = v->x;
    result->q2 = v->y;
    result->q3 = v->z;
    return result;
}

static inline float quaternionNormSquared(const fpQuaternion_t *q)
{
    return sq(q->q0) + sq(q->q1) + sq(q->q2) + sq(q->q3);
}

static inline fpQuaternion_t *quaternionMultiply(fpQuaternion_t *result, const fpQuaternion_t *a, const fpQuaternion_t *b)
{
    fpQuaternion_t p;
    p.q0 = a->q0 * b->q0 - a->q1 * b->q1 - a->q2 * b->q2 - a->q3 * b->q3;
    p.q1 = a->q0 * b->q1 + a->q1 * b->q0 + a->q2 * b->q3 - a->q3 * b->q2;
    p.q2 = a->q0 * b->q2 - a->q1 * b->q3 + a->q2 * b->q0 + a->q3 * b->q1;
    p.q3 = a->q0 * b->q3 + a->q1 * b->q2 - a->q2 * b->q1 + a->q3 * b->q0;
    *result = p;
    return result;
}

static inline fpQuaternion_t *quaternionScale(fpQuaternion_t *result, const fpQuaternion_t *a, float b)
{
    fpQuaternion_t p;
    p.q0 = a->q0 * b;
    p.q1 = a->q1 * b;
    p.q2 = a->q2 * b;
    p.q3 = a->q3 * b;
    *result = p;
    return result;
}

static inline fpQuaternion_t *quaternionConjugate(fpQuaternion_t *result, const fpQuaternion_t *q)
{
    result->q0 = q->q0;
    result->q1 = -q->q1;
    result->q2 = -q->q2;
    result->q3 = -q->q3;
    return result;
}

static inline fpQuaternion_t *quaternionNormalize(fpQuaternion_t *result, const fpQuaternion_t *q)
{
    const float mod = sqrtf(quaternionNormSquared(q));
    if (mod < 1e-6f) {
        result->q0 = 1.0f;
        result->q1 = 0.0f;
        result->q2 = 0.0f;
        result->q3 = 0.0f;
    } else {
        const float inv = 1.0f / mod;
        result->q0 = q->q0 * inv;
        result->q1 = q->q1 * inv;
        result->q2 = q->q2 * inv;
        result->q3 = q->q3 * inv;
    }
    return result;
}

static inline fpVector3_t *quaternionRotateVector(fpVector3_t *result, const fpVector3_t *vect, const fpQuaternion_t *ref)
{
    fpQuaternion_t vectQuat, refConj;
    vectQuat.q0 = 0.0f;
    vectQuat.q1 = vect->x;
    vectQuat.q2 = vect->y;
    vectQuat.q3 = vect->z;

    quaternionConjugate(&refConj, ref);
    quaternionMultiply(&vectQuat, &refConj, &vectQuat);
    quaternionMultiply(&vectQuat, &vectQuat, ref);

    result->x = vectQuat.q1;
    result->y = vectQuat.q2;
    result->z = vectQuat.q3;
    return result;
}

static inline fpVector3_t *quaternionRotateVectorInv(fpVector3_t *result, const fpVector3_t *vect, const fpQuaternion_t *ref)
{
    fpQuaternion_t vectQuat, refConj;
    vectQuat.q0 = 0.0f;
    vectQuat.q1 = vect->x;
    vectQuat.q2 = vect->y;
    vectQuat.q3 = vect->z;

    quaternionConjugate(&refConj, ref);
    quaternionMultiply(&vectQuat, ref, &vectQuat);
    quaternionMultiply(&vectQuat, &vectQuat, &refConj);

    result->x = vectQuat.q1;
    result->y = vectQuat.q2;
    result->z = vectQuat.q3;
    return result;
}
