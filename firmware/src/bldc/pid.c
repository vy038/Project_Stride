#include "pid.h"
#include <math.h>

// helper function to clamp a value between -lim and +lim
static float clampf(float x, float lim) { return fminf(fmaxf(x, -lim), lim); }

void pid_reset(pid_ctrl_t *p) {
    // reset everything to 0
    p->integral = 0.0f;
    p->prev_err = 0.0f;
    p->prev_out = 0.0f;
}

float pid_step(pid_ctrl_t *p, float err, float dt) {
    // trapezoidal accumulation integration, with clamping to avoid windup
    p->integral = clampf(p->integral + p->ki * dt * 0.5f * (err + p->prev_err), p->i_limit);

    // typical d term, but p->kd is 0 so it doesn't matter
    float d = p->kd * (err - p->prev_err) / dt;

    // get final u (voltage, clamp to PID_VEL_LIMIT), adds together calculated P and I terms
    float out = clampf(p->kp * err + p->integral + d, p->out_limit);

    // ramp limiter to ensure u it doesn't change by too much per step
    if (p->ramp > 0.0f) out = p->prev_out + clampf(out - p->prev_out, p->ramp * dt);

    // update previous to current
    p->prev_err = err;
    p->prev_out = out;

    // return the output
    return out;
}
