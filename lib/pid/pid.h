/*
 * C port of the Arduino PID Library v1.2.1
 * by Brett Beauregard <br3ttb@gmail.com> brettbeauregard.com
 * https://github.com/br3ttb/Arduino-PID-Library
 * Licensed under the MIT License (see LICENSE in this folder)
 *
 * Changes from the original:
 *  - plain C struct + functions instead of a C++ class, floats instead of doubles
 *  - no millis()/SetSampleTime - the caller runs pid_compute() at a fixed rate
 *  - no manual/auto mode or P_ON_M, only direct acting with P on error
 *  - anti-windup uses conditional integration (see pid.c)
 */
#ifndef PID_H
#define PID_H

typedef struct {
    float kp, ki, kd;       // ki and kd are pre-scaled by the sample time, like the original
    float out_min, out_max;
    float output_sum;
    float last_input;
    float d_alpha;          // 0 = no filtering, closer to 1 = smoother derivative (added)
    float d_filt;           // filtered change in input per sample (added)
    float d_deadband;       // derivative ignored below this many degrees per sample (added)
    float i_zone;           // integrate only while |error| <= this, 0 = always (added)
} pid_ctrl_t;

// SetTunings + SetOutputLimits rolled into one
void pid_init(pid_ctrl_t *p, float kp, float ki, float kd, float sample_s,
              float out_min, float out_max);

// Low-pass on the derivative term: d = alpha*d + (1-alpha)*new. Call after
// pid_init(). Stops measurement noise from showing up as duty jitter.
void pid_set_d_filter(pid_ctrl_t *p, float alpha);

// Derivative deadband: only the part of the (filtered) change in input that
// exceeds db, in degrees per sample, reaches the Kd term. Fast transients (heat
// up, load recovery) still get the full look-ahead; sensor scatter at the
// setpoint gets none. Call after pid_init(). 0 = off.
void pid_set_d_deadband(pid_ctrl_t *p, float db);

// Integral zone: the integral only accumulates while |error| is within zone
// degrees. Stops it winding up during the climb and after a big load dip, which
// otherwise leaves the tip sitting above the setpoint for 10+ s. Call after
// pid_init(). 0 = always integrate (original behaviour).
void pid_set_i_zone(pid_ctrl_t *p, float zone);

// Initialize() - call when switching the controller on so it picks up from
// the current input/output without a bump
void pid_initialize(pid_ctrl_t *p, float input, float output);

// Compute()
float pid_compute(pid_ctrl_t *p, float setpoint, float input);

#endif
