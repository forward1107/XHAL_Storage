/// \file    xhal_filter.h
/// \brief   算法层 — 一阶低通 / 移动平均 / 死区

#ifndef XHAL_FILTER_H
#define XHAL_FILTER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 一阶低通 ---- */
typedef struct { float alpha, last; } XHAL_LPF_t;

static inline void XHAL_LPF_Init(XHAL_LPF_t *f, float alpha, float init) {
    f->alpha = alpha; f->last = init;
}
static inline float XHAL_LPF_Update(XHAL_LPF_t *f, float raw) {
    f->last = f->alpha * raw + (1.0f - f->alpha) * f->last;
    return f->last;
}

/* ---- 移动平均 ---- */
#define XHAL_MA_SIZE 8
typedef struct { float buf[XHAL_MA_SIZE]; uint8_t idx, cnt; } XHAL_MA_t;

static inline void XHAL_MA_Init(XHAL_MA_t *m) { m->idx = m->cnt = 0; }
static inline float XHAL_MA_Update(XHAL_MA_t *m, float raw) {
    m->buf[m->idx] = raw;
    m->idx = (m->idx + 1) % XHAL_MA_SIZE;
    if (m->cnt < XHAL_MA_SIZE) m->cnt++;
    float s = 0; for (uint8_t i = 0; i < m->cnt; i++) s += m->buf[i];
    return s / (float)m->cnt;
}

/* ---- 死区 ---- */
static inline float XHAL_Deadband(float v, float th) {
    return (v > -th && v < th) ? 0.0f : v;
}

#ifdef __cplusplus
}
#endif

#endif /* XHAL_FILTER_H */
