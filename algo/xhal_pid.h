/// \file    xhal_pid.h
/// \brief   算法层 — PID 控制器（增量式 + 位置式）
/// \note    XHAL_ 前缀表示"这是自己的算法"

#ifndef XHAL_PID_H
#define XHAL_PID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float Kp, Ki, Kd;
    float out_max, out_min;
    float integral_limit;
} XHAL_PID_Coeff_t;

typedef struct {
    float err_prev;
    float integral;
    float output;
} XHAL_PID_State_t;

static inline void XHAL_PID_Init(XHAL_PID_State_t *s) {
    s->err_prev = s->integral = s->output = 0.0f;
}

static inline float XHAL_PID_Update(const XHAL_PID_Coeff_t *c,
                                    XHAL_PID_State_t *s,
                                    float target, float actual) {
    float e = target - actual;
    float p = c->Kp * e;
    s->integral += e;
    if (s->integral >  c->integral_limit) s->integral =  c->integral_limit;
    if (s->integral < -c->integral_limit) s->integral = -c->integral_limit;
    float i = c->Ki * s->integral;
    float d = c->Kd * (e - s->err_prev);
    s->err_prev = e;
    float out = p + i + d;
    if (out > c->out_max) out = c->out_max;
    if (out < c->out_min) out = c->out_min;
    s->output = out;
    return out;
}

static inline float XHAL_PID_Position(const XHAL_PID_Coeff_t *c,
                                      float target, float actual) {
    float e = target - actual;
    float out = c->Kp * e;
    if (out > c->out_max) out = c->out_max;
    if (out < c->out_min) out = c->out_min;
    return out;
}

#ifdef __cplusplus
}
#endif

#endif /* XHAL_PID_H */
