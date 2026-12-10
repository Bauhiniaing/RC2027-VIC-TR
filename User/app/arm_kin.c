#include "arm_kin.h"
#include <math.h>

void arm_kin_fk(const arm_kin_t *k, float q1, float q2, float *x, float *y)
{
    *x = k->l1 * cosf(q1) + k->l2 * cosf(q1 + q2);
    *y = k->l1 * sinf(q1) + k->l2 * sinf(q1 + q2);
}

int arm_kin_ik(const arm_kin_t *k, float x, float y, float *q1, float *q2)
{
    float l1 = k->l1, l2 = k->l2;
    float r2 = x * x + y * y;

    /* 余弦定理: cos(q2) = (r^2 - L1^2 - L2^2) / (2*L1*L2) */
    float c2 = (r2 - l1 * l1 - l2 * l2) / (2.0f * l1 * l2);
    if (c2 > 1.0f || c2 < -1.0f) return -1;   /* 超出工作空间 */

    float s2 = (float)k->elbow * sqrtf(1.0f - c2 * c2);
    *q2 = atan2f(s2, c2);
    *q1 = atan2f(y, x) - atan2f(l2 * s2, l1 + l2 * c2);
    return 0;
}
