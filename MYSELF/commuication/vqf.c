/*
 * @file vqf.c
 * @brief VQF C99 实现 (6D 模式)。
 * 以官方 C++ 参考实现 (github.com/dlaidig/vqf, MIT License) 为基准移植。
 */

#include "vqf.h"

#include <math.h>
#include <string.h>

#define VQF_EPS   1.192092896e-07f   /* FLT_EPSILON */
#define VQF_PI    3.14159265358979323846264338327950288
#define VQF_SQRT2 1.41421356237309504880168872420969808

/* -------------------------------------------------------------------------- */
/* 基本数学                                                                    */
/* -------------------------------------------------------------------------- */

static vqf_real_t vqf_square(vqf_real_t x) { return x * x; }

static vqf_real_t vqf_norm(const vqf_real_t vec[], uint16_t n)
{
    vqf_real_t s = 0.0f;
    uint16_t i;
    for (i = 0U; i < n; ++i) {
        s += vec[i] * vec[i];
    }
    return (vqf_real_t)sqrt((double)s);
}

static void vqf_normalize(vqf_real_t vec[], uint16_t n)
{
    vqf_real_t nrm = vqf_norm(vec, n);
    uint16_t i;
    if (nrm < VQF_EPS) {
        return;
    }
    for (i = 0U; i < n; ++i) {
        vec[i] /= nrm;
    }
}

static void vqf_clip(vqf_real_t vec[], uint16_t n, vqf_real_t minv, vqf_real_t maxv)
{
    uint16_t i;
    for (i = 0U; i < n; ++i) {
        if (vec[i] < minv) {
            vec[i] = minv;
        } else if (vec[i] > maxv) {
            vec[i] = maxv;
        }
    }
}

/* -------------------------------------------------------------------------- */
/* 四元数                                                                      */
/* -------------------------------------------------------------------------- */

static void vqf_quat_multiply(const vqf_real_t q1[4], const vqf_real_t q2[4], vqf_real_t out[4])
{
    vqf_real_t w = q1[0] * q2[0] - q1[1] * q2[1] - q1[2] * q2[2] - q1[3] * q2[3];
    vqf_real_t x = q1[0] * q2[1] + q1[1] * q2[0] + q1[2] * q2[3] - q1[3] * q2[2];
    vqf_real_t y = q1[0] * q2[2] - q1[1] * q2[3] + q1[2] * q2[0] + q1[3] * q2[1];
    vqf_real_t z = q1[0] * q2[3] + q1[1] * q2[2] - q1[2] * q2[1] + q1[3] * q2[0];
    out[0] = w;
    out[1] = x;
    out[2] = y;
    out[3] = z;
}

static void vqf_quat_set_identity(vqf_real_t out[4])
{
    out[0] = 1.0f;
    out[1] = 0.0f;
    out[2] = 0.0f;
    out[3] = 0.0f;
}

static void vqf_quat_rotate(const vqf_real_t q[4], const vqf_real_t v[3], vqf_real_t out[3])
{
    vqf_real_t x = (1.0f - 2.0f * q[2] * q[2] - 2.0f * q[3] * q[3]) * v[0]
                 + 2.0f * v[1] * (q[2] * q[1] - q[0] * q[3])
                 + 2.0f * v[2] * (q[0] * q[2] + q[3] * q[1]);
    vqf_real_t y = 2.0f * v[0] * (q[0] * q[3] + q[2] * q[1])
                 + v[1] * (1.0f - 2.0f * q[1] * q[1] - 2.0f * q[3] * q[3])
                 + 2.0f * v[2] * (q[2] * q[3] - q[1] * q[0]);
    vqf_real_t z = 2.0f * v[0] * (q[3] * q[1] - q[0] * q[2])
                 + 2.0f * v[1] * (q[0] * q[1] + q[3] * q[2])
                 + v[2] * (1.0f - 2.0f * q[1] * q[1] - 2.0f * q[2] * q[2]);
    out[0] = x;
    out[1] = y;
    out[2] = z;
}

/* -------------------------------------------------------------------------- */
/* 滤波器                                                                      */
/* -------------------------------------------------------------------------- */


static void vqf_filter_coeffs(vqf_real_t tau, vqf_real_t ts, vqf_double_t out_b[3], vqf_double_t out_a[2])
{
    vqf_double_t fc, c, d, b0;

    /* tau < ts/2 时直接用直通, 避免不稳定 */
    if (tau < ts / 2.0f) {
        out_b[0] = 1.0;
        out_b[1] = 0.0;
        out_b[2] = 0.0;
        out_a[0] = 0.0;
        out_a[1] = 0.0;
        return;
    }

    fc = (VQF_SQRT2 / (2.0 * VQF_PI)) / (vqf_double_t)tau;
    c = tan(VQF_PI * fc * (vqf_double_t)ts);
    d = c * c + sqrt(2.0) * c + 1.0;
    b0 = c * c / d;
    out_b[0] = b0;
    out_b[1] = 2.0 * b0;
    out_b[2] = b0;
    out_a[0] = 2.0 * (c * c - 1.0) / d;
    out_a[1] = (1.0 - sqrt(2.0) * c + c * c) / d;
}

static void vqf_filter_initial_state(vqf_real_t x0, const vqf_double_t b[3],
                                     const vqf_double_t a[2], vqf_double_t out[2])
{
    out[0] = (vqf_double_t)x0 * (1.0 - b[0]);
    out[1] = (vqf_double_t)x0 * (b[2] - a[1]);
}

static void vqf_filter_adapt_state(const vqf_real_t last_y[], uint16_t n,
                                   const vqf_double_t b_old[3], const vqf_double_t a_old[2],
                                   const vqf_double_t b_new[3], const vqf_double_t a_new[2],
                                   vqf_double_t state[])
{
    uint16_t i;
    if (isnan(state[0])) {
        return;
    }
    for (i = 0U; i < n; ++i) {
        state[2U * i]     += (b_old[0] - b_new[0]) * (vqf_double_t)last_y[i];
        state[2U * i + 1U] += (b_old[1] - b_new[1] - a_old[0] + a_new[0]) * (vqf_double_t)last_y[i];
    }
}

static vqf_real_t vqf_filter_step(vqf_real_t x, const vqf_double_t b[3],
                                  const vqf_double_t a[2], vqf_double_t state[2])
{
    vqf_double_t y = b[0] * (vqf_double_t)x + state[0];
    state[0] = b[1] * (vqf_double_t)x - a[0] * y + state[1];
    state[1] = b[2] * (vqf_double_t)x - a[1] * y;
    return (vqf_real_t)y;
}

static void vqf_filter_vec(const vqf_real_t x[], uint16_t n, vqf_real_t tau, vqf_real_t ts,
                           const vqf_double_t b[3], const vqf_double_t a[2],
                           vqf_double_t state[], vqf_real_t out[])
{
    uint16_t i;

    if (isnan(state[0])) {
        /* 初始化阶段: 前 tau 时长内用均值 */
        if (isnan(state[1])) {
            state[1] = 0.0;
            for (i = 0U; i < n; ++i) {
                state[2U + i] = 0.0;
            }
        }
        state[1] += 1.0;
        for (i = 0U; i < n; ++i) {
            state[2U + i] += (vqf_double_t)x[i];
            out[i] = (vqf_real_t)(state[2U + i] / state[1]);
        }
        if ((vqf_real_t)state[1] * ts >= tau) {
            for (i = 0U; i < n; ++i) {
                vqf_filter_initial_state(out[i], b, a, state + 2U * i);
            }
        }
        return;
    }

    for (i = 0U; i < n; ++i) {
        out[i] = vqf_filter_step(x[i], b, a, state + 2U * i);
    }
}

/* -------------------------------------------------------------------------- */
/* 3x3 矩阵                                                                    */
/* -------------------------------------------------------------------------- */

static void vqf_matrix3_scaled_identity(vqf_real_t scale, vqf_real_t out[9])
{
    out[0] = scale; out[1] = 0.0f;   out[2] = 0.0f;
    out[3] = 0.0f;  out[4] = scale;  out[5] = 0.0f;
    out[6] = 0.0f;  out[7] = 0.0f;   out[8] = scale;
}

static void vqf_matrix3_multiply(const vqf_real_t a[9], const vqf_real_t b[9], vqf_real_t out[9])
{
    vqf_real_t t[9];
    t[0] = a[0]*b[0] + a[1]*b[3] + a[2]*b[6];
    t[1] = a[0]*b[1] + a[1]*b[4] + a[2]*b[7];
    t[2] = a[0]*b[2] + a[1]*b[5] + a[2]*b[8];
    t[3] = a[3]*b[0] + a[4]*b[3] + a[5]*b[6];
    t[4] = a[3]*b[1] + a[4]*b[4] + a[5]*b[7];
    t[5] = a[3]*b[2] + a[4]*b[5] + a[5]*b[8];
    t[6] = a[6]*b[0] + a[7]*b[3] + a[8]*b[6];
    t[7] = a[6]*b[1] + a[7]*b[4] + a[8]*b[7];
    t[8] = a[6]*b[2] + a[7]*b[5] + a[8]*b[8];
    memcpy(out, t, sizeof(t));
}

/* out = a^T * b */
static void vqf_matrix3_multiply_tps_first(const vqf_real_t a[9], const vqf_real_t b[9], vqf_real_t out[9])
{
    vqf_real_t t[9];
    t[0] = a[0]*b[0] + a[3]*b[3] + a[6]*b[6];
    t[1] = a[0]*b[1] + a[3]*b[4] + a[6]*b[7];
    t[2] = a[0]*b[2] + a[3]*b[5] + a[6]*b[8];
    t[3] = a[1]*b[0] + a[4]*b[3] + a[7]*b[6];
    t[4] = a[1]*b[1] + a[4]*b[4] + a[7]*b[7];
    t[5] = a[1]*b[2] + a[4]*b[5] + a[7]*b[8];
    t[6] = a[2]*b[0] + a[5]*b[3] + a[8]*b[6];
    t[7] = a[2]*b[1] + a[5]*b[4] + a[8]*b[7];
    t[8] = a[2]*b[2] + a[5]*b[5] + a[8]*b[8];
    memcpy(out, t, sizeof(t));
}

/* out = a * b^T */
static void vqf_matrix3_multiply_tps_second(const vqf_real_t a[9], const vqf_real_t b[9], vqf_real_t out[9])
{
    vqf_real_t t[9];
    t[0] = a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
    t[1] = a[0]*b[3] + a[1]*b[4] + a[2]*b[5];
    t[2] = a[0]*b[6] + a[1]*b[7] + a[2]*b[8];
    t[3] = a[3]*b[0] + a[4]*b[1] + a[5]*b[2];
    t[4] = a[3]*b[3] + a[4]*b[4] + a[5]*b[5];
    t[5] = a[3]*b[6] + a[4]*b[7] + a[5]*b[8];
    t[6] = a[6]*b[0] + a[7]*b[1] + a[8]*b[2];
    t[7] = a[6]*b[3] + a[7]*b[4] + a[8]*b[5];
    t[8] = a[6]*b[6] + a[7]*b[7] + a[8]*b[8];
    memcpy(out, t, sizeof(t));
}

static int vqf_matrix3_inv(const vqf_real_t in[9], vqf_real_t out[9])
{
    vqf_double_t A = (vqf_double_t)in[4]*in[8] - (vqf_double_t)in[5]*in[7];
    vqf_double_t D = (vqf_double_t)in[2]*in[7] - (vqf_double_t)in[1]*in[8];
    vqf_double_t G = (vqf_double_t)in[1]*in[5] - (vqf_double_t)in[2]*in[4];
    vqf_double_t B = (vqf_double_t)in[5]*in[6] - (vqf_double_t)in[3]*in[8];
    vqf_double_t E = (vqf_double_t)in[0]*in[8] - (vqf_double_t)in[2]*in[6];
    vqf_double_t H = (vqf_double_t)in[2]*in[3] - (vqf_double_t)in[0]*in[5];
    vqf_double_t C = (vqf_double_t)in[3]*in[7] - (vqf_double_t)in[4]*in[6];
    vqf_double_t F = (vqf_double_t)in[1]*in[6] - (vqf_double_t)in[0]*in[7];
    vqf_double_t I = (vqf_double_t)in[0]*in[4] - (vqf_double_t)in[1]*in[3];

    vqf_double_t det = (vqf_double_t)in[0]*A + (vqf_double_t)in[1]*B + (vqf_double_t)in[2]*C;

    if (det >= -(vqf_double_t)VQF_EPS && det <= (vqf_double_t)VQF_EPS) {
        uint16_t i;
        for (i = 0U; i < 9U; ++i) {
            out[i] = 0.0f;
        }
        return 0;
    }

    out[0] = (vqf_real_t)(A / det);
    out[1] = (vqf_real_t)(D / det);
    out[2] = (vqf_real_t)(G / det);
    out[3] = (vqf_real_t)(B / det);
    out[4] = (vqf_real_t)(E / det);
    out[5] = (vqf_real_t)(H / det);
    out[6] = (vqf_real_t)(C / det);
    out[7] = (vqf_real_t)(F / det);
    out[8] = (vqf_real_t)(I / det);
    return 1;
}

/* -------------------------------------------------------------------------- */
/* 公开接口                                                                    */
/* -------------------------------------------------------------------------- */

static void vqf_set_default_params(VqfParams *p)
{
    p->tauAcc = 3.0f;
    p->tauMag = 9.0f;
    p->motionBiasEstEnabled = 1U;
    p->restBiasEstEnabled = 1U;
    p->biasSigmaInit = 0.5f;
    p->biasForgettingTime = 100.0f;
    p->biasClip = 2.0f;
    p->biasSigmaMotion = 0.1f;
    p->biasVerticalForgettingFactor = 0.0001f;
    p->biasSigmaRest = 0.03f;
    p->restMinT = 1.5f;
    p->restFilterTau = 0.5f;
    p->restThGyr = 2.0f;
    p->restThAcc = 0.5f;
}

void Vqf_Reset(Vqf *vqf)
{
    uint16_t i;

    vqf_quat_set_identity(vqf->state.gyrQuat);
    vqf_quat_set_identity(vqf->state.accQuat);
    vqf->state.delta = 0.0f;
    vqf->state.restDetected = 0U;

    for (i = 0U; i < 3U; ++i) {
        vqf->state.lastAccLp[i] = 0.0f;
    }
    for (i = 0U; i < 6U; ++i) {
        vqf->state.accLpState[i] = NAN;
    }
    vqf->state.lastAccCorrAngularRate = 0.0f;

    for (i = 0U; i < 3U; ++i) {
        vqf->state.bias[i] = 0.0f;
    }
    vqf_matrix3_scaled_identity(vqf->coeffs.biasP0, vqf->state.biasP);

    for (i = 0U; i < 18U; ++i) {
        vqf->state.motionBiasEstRLpState[i] = NAN;
    }
    for (i = 0U; i < 4U; ++i) {
        vqf->state.motionBiasEstBiasLpState[i] = NAN;
    }

    vqf->state.restLastSquaredDeviations[0] = 0.0f;
    vqf->state.restLastSquaredDeviations[1] = 0.0f;
    vqf->state.restT = 0.0f;
    for (i = 0U; i < 3U; ++i) {
        vqf->state.restLastGyrLp[i] = 0.0f;
        vqf->state.restLastAccLp[i] = 0.0f;
    }
    for (i = 0U; i < 6U; ++i) {
        vqf->state.restGyrLpState[i] = NAN;
        vqf->state.restAccLpState[i] = NAN;
    }
}

static void vqf_setup(Vqf *vqf)
{
    VqfCoeffs *c = &vqf->coeffs;
    VqfParams *p = &vqf->params;

    vqf_filter_coeffs(p->tauAcc, c->accTs, c->accLpB, c->accLpA);

    c->biasP0 = vqf_square(p->biasSigmaInit * 100.0f);
    c->biasV = vqf_square(0.1f * 100.0f) * c->accTs / p->biasForgettingTime;

    {
        vqf_real_t p_motion = vqf_square(p->biasSigmaMotion * 100.0f);
        vqf_real_t forget = p->biasVerticalForgettingFactor;
        if (forget < 1e-10f) {
            forget = 1e-10f;
        }
        c->biasMotionW = vqf_square(p_motion) / c->biasV + p_motion;
        c->biasVerticalW = c->biasMotionW / forget;
    }

    {
        vqf_real_t p_rest = vqf_square(p->biasSigmaRest * 100.0f);
        c->biasRestW = vqf_square(p_rest) / c->biasV + p_rest;
    }

    vqf_filter_coeffs(p->restFilterTau, c->gyrTs, c->restGyrLpB, c->restGyrLpA);
    vqf_filter_coeffs(p->restFilterTau, c->accTs, c->restAccLpB, c->restAccLpA);

    Vqf_Reset(vqf);
}

void Vqf_Init(Vqf *vqf, vqf_real_t gyrTs, vqf_real_t accTs)
{
    vqf_set_default_params(&vqf->params);
    vqf->coeffs.gyrTs = gyrTs;
    vqf->coeffs.accTs = accTs > 0.0f ? accTs : gyrTs;
    vqf_setup(vqf);
}

void Vqf_SetTauAcc(Vqf *vqf, vqf_real_t tauAcc)
{
    vqf_double_t new_b[3];
    vqf_double_t new_a[2];

    if (vqf->params.tauAcc == tauAcc) {
        return;
    }
    vqf->params.tauAcc = tauAcc;

    vqf_filter_coeffs(tauAcc, vqf->coeffs.accTs, new_b, new_a);
    vqf_filter_adapt_state(vqf->state.lastAccLp, 3U, vqf->coeffs.accLpB, vqf->coeffs.accLpA,
                           new_b, new_a, vqf->state.accLpState);

    {
        vqf_real_t r[9];
        vqf_real_t bias_lp[2];
        uint16_t i;
        for (i = 0U; i < 9U; ++i) {
            r[i] = (vqf_real_t)vqf->state.motionBiasEstRLpState[2U * i];
        }
        vqf_filter_adapt_state(r, 9U, vqf->coeffs.accLpB, vqf->coeffs.accLpA,
                               new_b, new_a, vqf->state.motionBiasEstRLpState);
        for (i = 0U; i < 2U; ++i) {
            bias_lp[i] = (vqf_real_t)vqf->state.motionBiasEstBiasLpState[2U * i];
        }
        vqf_filter_adapt_state(bias_lp, 2U, vqf->coeffs.accLpB, vqf->coeffs.accLpA,
                               new_b, new_a, vqf->state.motionBiasEstBiasLpState);
    }

    vqf->coeffs.accLpB[0] = new_b[0];
    vqf->coeffs.accLpB[1] = new_b[1];
    vqf->coeffs.accLpB[2] = new_b[2];
    vqf->coeffs.accLpA[0] = new_a[0];
    vqf->coeffs.accLpA[1] = new_a[1];
}

void Vqf_UpdateGyr(Vqf *vqf, const vqf_real_t gyr[3])
{
    vqf_real_t gyr_no_bias[3];
    vqf_real_t gyr_norm, angle;
    vqf_real_t step_quat[4];

    /* 静止检测 */
    if (vqf->params.restBiasEstEnabled) {
        vqf_real_t bias_clip = vqf->params.biasClip * (vqf_real_t)(VQF_PI / 180.0);
        vqf_filter_vec(gyr, 3U, vqf->params.restFilterTau, vqf->coeffs.gyrTs,
                       vqf->coeffs.restGyrLpB, vqf->coeffs.restGyrLpA,
                       vqf->state.restGyrLpState, vqf->state.restLastGyrLp);

        vqf->state.restLastSquaredDeviations[0] =
            vqf_square(gyr[0] - vqf->state.restLastGyrLp[0]) +
            vqf_square(gyr[1] - vqf->state.restLastGyrLp[1]) +
            vqf_square(gyr[2] - vqf->state.restLastGyrLp[2]);

        if (vqf->state.restLastSquaredDeviations[0] >=
                vqf_square(vqf->params.restThGyr * (vqf_real_t)(VQF_PI / 180.0))
            || fabsf(vqf->state.restLastGyrLp[0]) > bias_clip
            || fabsf(vqf->state.restLastGyrLp[1]) > bias_clip
            || fabsf(vqf->state.restLastGyrLp[2]) > bias_clip) {
            vqf->state.restT = 0.0f;
            vqf->state.restDetected = 0U;
        }
    }

    /* 去零偏 */
    gyr_no_bias[0] = gyr[0] - vqf->state.bias[0];
    gyr_no_bias[1] = gyr[1] - vqf->state.bias[1];
    gyr_no_bias[2] = gyr[2] - vqf->state.bias[2];

    /* 陀螺预测步 */
    gyr_norm = vqf_norm(gyr_no_bias, 3U);
    angle = gyr_norm * vqf->coeffs.gyrTs;
    if (gyr_norm > VQF_EPS) {
        vqf_real_t c = cosf(angle * 0.5f);
        vqf_real_t s = sinf(angle * 0.5f) / gyr_norm;
        step_quat[0] = c;
        step_quat[1] = s * gyr_no_bias[0];
        step_quat[2] = s * gyr_no_bias[1];
        step_quat[3] = s * gyr_no_bias[2];
        vqf_quat_multiply(vqf->state.gyrQuat, step_quat, vqf->state.gyrQuat);
        vqf_normalize(vqf->state.gyrQuat, 4U);
    }
}

void Vqf_UpdateAcc(Vqf *vqf, const vqf_real_t acc[3])
{
    vqf_real_t acc_earth[3];
    vqf_real_t acc_corr_quat[4];
    vqf_real_t q_w;

    if (acc[0] == 0.0f && acc[1] == 0.0f && acc[2] == 0.0f) {
        return;
    }

    /* 静止检测 */
    if (vqf->params.restBiasEstEnabled) {
        vqf_filter_vec(acc, 3U, vqf->params.restFilterTau, vqf->coeffs.accTs,
                       vqf->coeffs.restAccLpB, vqf->coeffs.restAccLpA,
                       vqf->state.restAccLpState, vqf->state.restLastAccLp);

        vqf->state.restLastSquaredDeviations[1] =
            vqf_square(acc[0] - vqf->state.restLastAccLp[0]) +
            vqf_square(acc[1] - vqf->state.restLastAccLp[1]) +
            vqf_square(acc[2] - vqf->state.restLastAccLp[2]);

        if (vqf->state.restLastSquaredDeviations[1] >= vqf_square(vqf->params.restThAcc)) {
            vqf->state.restT = 0.0f;
            vqf->state.restDetected = 0U;
        } else {
            vqf->state.restT += vqf->coeffs.accTs;
            if (vqf->state.restT >= vqf->params.restMinT) {
                vqf->state.restDetected = 1U;
            }
        }
    }

    /* 把加速度旋转到惯性系, 再低通 */
    vqf_quat_rotate(vqf->state.gyrQuat, acc, acc_earth);
    vqf_filter_vec(acc_earth, 3U, vqf->params.tauAcc, vqf->coeffs.accTs,
                   vqf->coeffs.accLpB, vqf->coeffs.accLpA,
                   vqf->state.accLpState, vqf->state.lastAccLp);

    /* 变换到 6D 地系并归一化 */
    vqf_quat_rotate(vqf->state.accQuat, vqf->state.lastAccLp, acc_earth);
    vqf_normalize(acc_earth, 3U);

    /* 倾角修正 */
    q_w = sqrtf((acc_earth[2] + 1.0f) * 0.5f);
    if (q_w > 1e-6f) {
        acc_corr_quat[0] = q_w;
        acc_corr_quat[1] = 0.5f * acc_earth[1] / q_w;
        acc_corr_quat[2] = -0.5f * acc_earth[0] / q_w;
        acc_corr_quat[3] = 0.0f;
    } else {
        acc_corr_quat[0] = 0.0f;
        acc_corr_quat[1] = 1.0f;
        acc_corr_quat[2] = 0.0f;
        acc_corr_quat[3] = 0.0f;
    }
    vqf_quat_multiply(acc_corr_quat, vqf->state.accQuat, vqf->state.accQuat);
    vqf_normalize(vqf->state.accQuat, 4U);

    vqf->state.lastAccCorrAngularRate = acosf(acc_earth[2]) / vqf->coeffs.accTs;

    /* 零偏估计 (运动 + 静止) */
    if (vqf->params.motionBiasEstEnabled || vqf->params.restBiasEstEnabled) {
        vqf_real_t bias_clip = vqf->params.biasClip * (vqf_real_t)(VQF_PI / 180.0);
        vqf_real_t acc_gyr_quat[4];
        vqf_real_t r[9];
        vqf_real_t bias_lp[2];
        vqf_real_t w[3];
        vqf_real_t e[3];

        Vqf_GetQuat6D(vqf, acc_gyr_quat);
        r[0] = 1.0f - 2.0f * vqf_square(acc_gyr_quat[2]) - 2.0f * vqf_square(acc_gyr_quat[3]);
        r[1] = 2.0f * (acc_gyr_quat[2] * acc_gyr_quat[1] - acc_gyr_quat[0] * acc_gyr_quat[3]);
        r[2] = 2.0f * (acc_gyr_quat[0] * acc_gyr_quat[2] + acc_gyr_quat[3] * acc_gyr_quat[1]);
        r[3] = 2.0f * (acc_gyr_quat[0] * acc_gyr_quat[3] + acc_gyr_quat[2] * acc_gyr_quat[1]);
        r[4] = 1.0f - 2.0f * vqf_square(acc_gyr_quat[1]) - 2.0f * vqf_square(acc_gyr_quat[3]);
        r[5] = 2.0f * (acc_gyr_quat[2] * acc_gyr_quat[3] - acc_gyr_quat[1] * acc_gyr_quat[0]);
        r[6] = 2.0f * (acc_gyr_quat[3] * acc_gyr_quat[1] - acc_gyr_quat[0] * acc_gyr_quat[2]);
        r[7] = 2.0f * (acc_gyr_quat[0] * acc_gyr_quat[1] + acc_gyr_quat[3] * acc_gyr_quat[2]);
        r[8] = 1.0f - 2.0f * vqf_square(acc_gyr_quat[1]) - 2.0f * vqf_square(acc_gyr_quat[2]);

        bias_lp[0] = r[0] * vqf->state.bias[0] + r[1] * vqf->state.bias[1] + r[2] * vqf->state.bias[2];
        bias_lp[1] = r[3] * vqf->state.bias[0] + r[4] * vqf->state.bias[1] + r[5] * vqf->state.bias[2];

        vqf_filter_vec(r, 9U, vqf->params.tauAcc, vqf->coeffs.accTs,
                       vqf->coeffs.accLpB, vqf->coeffs.accLpA,
                       vqf->state.motionBiasEstRLpState, r);
        vqf_filter_vec(bias_lp, 2U, vqf->params.tauAcc, vqf->coeffs.accTs,
                       vqf->coeffs.accLpB, vqf->coeffs.accLpA,
                       vqf->state.motionBiasEstBiasLpState, bias_lp);

        if (vqf->state.restDetected && vqf->params.restBiasEstEnabled) {
            e[0] = vqf->state.restLastGyrLp[0] - vqf->state.bias[0];
            e[1] = vqf->state.restLastGyrLp[1] - vqf->state.bias[1];
            e[2] = vqf->state.restLastGyrLp[2] - vqf->state.bias[2];
            vqf_matrix3_scaled_identity(1.0f, r);
            w[0] = vqf->coeffs.biasRestW;
            w[1] = vqf->coeffs.biasRestW;
            w[2] = vqf->coeffs.biasRestW;
        } else if (vqf->params.motionBiasEstEnabled) {
            e[0] = -acc_earth[1] / vqf->coeffs.accTs + bias_lp[0]
                 - r[0] * vqf->state.bias[0] - r[1] * vqf->state.bias[1] - r[2] * vqf->state.bias[2];
            e[1] = acc_earth[0] / vqf->coeffs.accTs + bias_lp[1]
                 - r[3] * vqf->state.bias[0] - r[4] * vqf->state.bias[1] - r[5] * vqf->state.bias[2];
            e[2] = -r[6] * vqf->state.bias[0] - r[7] * vqf->state.bias[1] - r[8] * vqf->state.bias[2];
            w[0] = vqf->coeffs.biasMotionW;
            w[1] = vqf->coeffs.biasMotionW;
            w[2] = vqf->coeffs.biasVerticalW;
        } else {
            w[0] = -1.0f;
            w[1] = -1.0f;
            w[2] = -1.0f;
        }

        /* KF 更新 step1: P = P + V */
        if (vqf->state.biasP[0] < vqf->coeffs.biasP0) {
            vqf->state.biasP[0] += vqf->coeffs.biasV;
        }
        if (vqf->state.biasP[4] < vqf->coeffs.biasP0) {
            vqf->state.biasP[4] += vqf->coeffs.biasV;
        }
        if (vqf->state.biasP[8] < vqf->coeffs.biasP0) {
            vqf->state.biasP[8] += vqf->coeffs.biasV;
        }

        if (w[0] >= 0.0f) {
            vqf_real_t k[9];
            uint16_t i;

            vqf_clip(e, 3U, -bias_clip, bias_clip);

            vqf_matrix3_multiply_tps_second(vqf->state.biasP, r, k);
            vqf_matrix3_multiply(r, k, k);
            k[0] += w[0];
            k[4] += w[1];
            k[8] += w[2];
            vqf_matrix3_inv(k, k);
            vqf_matrix3_multiply_tps_first(r, k, k);
            vqf_matrix3_multiply(vqf->state.biasP, k, k);

            vqf->state.bias[0] += k[0] * e[0] + k[1] * e[1] + k[2] * e[2];
            vqf->state.bias[1] += k[3] * e[0] + k[4] * e[1] + k[5] * e[2];
            vqf->state.bias[2] += k[6] * e[0] + k[7] * e[1] + k[8] * e[2];

            vqf_matrix3_multiply(k, r, k);
            vqf_matrix3_multiply(k, vqf->state.biasP, k);
            for (i = 0U; i < 9U; ++i) {
                vqf->state.biasP[i] -= k[i];
            }

            vqf_clip(vqf->state.bias, 3U, -bias_clip, bias_clip);
        }
    }
}

void Vqf_GetQuat6D(const Vqf *vqf, vqf_real_t out[4])
{
    vqf_quat_multiply(vqf->state.accQuat, vqf->state.gyrQuat, out);
}

void Vqf_GetQuat3D(const Vqf *vqf, vqf_real_t out[4])
{
    out[0] = vqf->state.gyrQuat[0];
    out[1] = vqf->state.gyrQuat[1];
    out[2] = vqf->state.gyrQuat[2];
    out[3] = vqf->state.gyrQuat[3];
}

vqf_real_t Vqf_GetBiasEstimate(const Vqf *vqf, vqf_real_t out[3])
{
    vqf_real_t sum1, sum2, sum3, p;

    if (out != NULL) {
        out[0] = vqf->state.bias[0];
        out[1] = vqf->state.bias[1];
        out[2] = vqf->state.bias[2];
    }

    sum1 = fabsf(vqf->state.biasP[0]) + fabsf(vqf->state.biasP[1]) + fabsf(vqf->state.biasP[2]);
    sum2 = fabsf(vqf->state.biasP[3]) + fabsf(vqf->state.biasP[4]) + fabsf(vqf->state.biasP[5]);
    sum3 = fabsf(vqf->state.biasP[6]) + fabsf(vqf->state.biasP[7]) + fabsf(vqf->state.biasP[8]);
    p = sum1;
    if (sum2 > p) {
        p = sum2;
    }
    if (sum3 > p) {
        p = sum3;
    }
    if (p > vqf->coeffs.biasP0) {
        p = vqf->coeffs.biasP0;
    }
    return sqrtf(p) * (vqf_real_t)(VQF_PI / 100.0 / 180.0);
}

uint8_t Vqf_GetRestDetected(const Vqf *vqf)
{
    return vqf->state.restDetected;
}