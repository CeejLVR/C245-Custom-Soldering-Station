/*
 * C port of the Arduino PID Library v1.2.1 by Brett Beauregard (MIT License).
 * See pid.h for what changed.
 */
#include "pid.h"

static float clamp(float v, float lo, float hi) {
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

void pid_init(pid_ctrl_t *p, float kp, float ki, float kd, float sample_s,
              float out_min, float out_max) {
    p->kp = kp;
    p->ki = ki * sample_s;
    p->kd = kd / sample_s;
    p->out_min = out_min;
    p->out_max = out_max;
    p->output_sum = 0.0f;
    p->last_input = 0.0f;
    p->d_alpha = 0.0f;
    p->d_filt = 0.0f;
    p->d_deadband = 0.0f;
    p->i_zone = 0.0f;
}

void pid_set_d_filter(pid_ctrl_t *p, float alpha) {
    p->d_alpha = clamp(alpha, 0.0f, 0.95f);
}

void pid_set_d_deadband(pid_ctrl_t *p, float db) {
    p->d_deadband = db < 0.0f ? 0.0f : db;
}

void pid_set_i_zone(pid_ctrl_t *p, float zone) {
    p->i_zone = zone < 0.0f ? 0.0f : zone;
}

void pid_initialize(pid_ctrl_t *p, float input, float output) {
    p->output_sum = clamp(output, p->out_min, p->out_max);
    p->last_input = input;
    p->d_filt = 0.0f;
}

float pid_compute(pid_ctrl_t *p, float setpoint, float input) {
    float error = setpoint - input;
    float d_raw = input - p->last_input;     // derivative on measurement, no kick on setpoint change
    p->d_filt = p->d_alpha * p->d_filt + (1.0f - p->d_alpha) * d_raw;
    // Deadband: shrink the derivative toward zero by d_deadband. Small noise-sized
    // changes vanish, big ones pass through almost unchanged.
    float d_input = p->d_filt;
    if (d_input > p->d_deadband) d_input -= p->d_deadband;
    else if (d_input < -p->d_deadband) d_input += p->d_deadband;
    else d_input = 0.0f;

    // Integral zone: outside it the integral holds its value instead of growing.
    float abs_err = error < 0.0f ? -error : error;
    float i_step = (p->i_zone > 0.0f && abs_err > p->i_zone) ? 0.0f : p->ki * error;
    float sum = clamp(p->output_sum + i_step, p->out_min, p->out_max);
    float output = p->kp * error + sum - p->kd * d_input;

    // Changed from the original: it always keeps the new sum (clamped to the
    // output limits). For a soldering iron heating from cold that leaves the
    // integral parked at max the whole way up and it overshoots. Here the sum
    // only grows while the output isn't saturated, or when it would pull the
    // output back off the limit.
    if (output > p->out_max) {
        output = p->out_max;
        if (error < 0.0f) p->output_sum = sum;
    } else if (output < p->out_min) {
        output = p->out_min;
        if (error > 0.0f) p->output_sum = sum;
    } else {
        p->output_sum = sum;
    }

    p->last_input = input;
    return output;
}
