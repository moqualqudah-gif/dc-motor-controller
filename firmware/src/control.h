// control.h — 1 kHz control layer on top of the bridge: velocity estimation
// (100 Hz window + IIR filter), velocity PID (rung 9), and CSV step logging.
#pragma once
#include <stdbool.h>
#include <stdint.h>

void  control_init(void);
void  control_tick(void);            // 1 kHz, IRQ context (called before bridge_tick)
void  control_poll(void);            // main loop: flush pending step-log lines

float control_velocity(void);        // filtered, counts/s (motor shaft)

void  control_pid_enable(bool en);   // disabling zeroes duty target
bool  control_pid_enabled(void);
void  control_pid_set_gains(float kp, float ki, float kd);
void  control_pid_get_gains(float *kp, float *ki, float *kd);
void  control_pid_set_target(float counts_per_s);
float control_pid_target(void);

// Enable PID, step the velocity setpoint, stream CSV samples (10 ms apart)
// for duration_ms. Rung 9's "step response logged".
void  control_step(float counts_per_s, uint32_t duration_ms);
