#include "control.h"
#include "board.h"
#include "bridge.h"
#include "encoder.h"
#include "ina219.h"
#include <stdio.h>
#include "pico/stdlib.h"

// Velocity window: 10 ms (100 Hz). At full speed (~10.6 kcounts/s) that is
// ~106 counts/window; the IIR knocks down the low-speed quantization.
#define VEL_WINDOW_TICKS  10
#define VEL_IIR_ALPHA     0.25f

// Starting-point gains, duty-% per (counts/s). At 1000 counts/s of error,
// kp=0.01 asks for 10% duty. Tune at rung 9 (`pid kp/ki/kd ...`).
#define DEFAULT_KP  0.010f
#define DEFAULT_KI  0.020f
#define DEFAULT_KD  0.000f

static volatile float vel_filt;         // counts/s
static uint32_t tick_in_window;

static volatile bool  pid_on;
static float kp = DEFAULT_KP, ki = DEFAULT_KI, kd = DEFAULT_KD;
static volatile float pid_target;       // counts/s
static float integ, prev_err;

// Step-log handoff: control_tick (IRQ) fills one slot per 10 ms window,
// control_poll (main) prints it. A missed slot is dropped, never blocked on.
typedef struct { uint32_t ms; float sp, vel, duty; } log_sample_t;
static volatile log_sample_t log_slot;
static volatile bool     log_fresh;
static volatile uint32_t log_windows_left;
static volatile uint32_t log_t0_ms;   // volatile: written in main, read in tick

void control_init(void) {
    vel_filt = 0.0f;
    tick_in_window = 0;
    pid_on = false;
    pid_target = 0.0f;
    integ = prev_err = 0.0f;
    log_windows_left = 0;
    log_fresh = false;
}

static void pid_update(float dt) {
    float err = pid_target - vel_filt;
    float lim = bridge_max_duty();

    integ += err * dt;
    float d = (err - prev_err) / dt;
    prev_err = err;

    float out = kp * err + ki * integ + kd * d;
    if (out >  lim) { out =  lim; integ -= err * dt; }   // anti-windup: undo
    if (out < -lim) { out = -lim; integ -= err * dt; }
    bridge_request_duty(out);
}

void control_tick(void) {
    if (++tick_in_window < VEL_WINDOW_TICKS) return;
    tick_in_window = 0;

    // 100 Hz: velocity estimate, PID, log capture.
    const float dt = (float)VEL_WINDOW_TICKS / 1000.0f;
    float raw = (float)encoder_take_delta() / dt;
    vel_filt += VEL_IIR_ALPHA * (raw - vel_filt);

    if (pid_on) pid_update(dt);

    if (log_windows_left > 0) {
        log_windows_left--;
        log_slot.ms   = to_ms_since_boot(get_absolute_time()) - log_t0_ms;
        log_slot.sp   = pid_target;
        log_slot.vel  = vel_filt;
        log_slot.duty = bridge_duty();
        log_fresh = true;
    }
}

void control_poll(void) {
    if (!log_fresh) return;
    log_sample_t s = { log_slot.ms, log_slot.sp, log_slot.vel, log_slot.duty };
    log_fresh = false;
    // Current is read here (main loop) — I2C never runs in IRQ context.
    float ma = 0.0f;
    if (ina219_ok()) ina219_read_current_ma(&ma);
    printf("%lu,%.0f,%.0f,%.1f,%.1f\n",
           (unsigned long)s.ms, s.sp, s.vel, s.duty, ma);
    if (log_windows_left == 0) printf("# step log done\n");
}

float control_velocity(void) { return vel_filt; }

void control_pid_enable(bool en) {
    if (en && !pid_on) { integ = 0.0f; prev_err = 0.0f; }
    pid_on = en;
    if (!en) bridge_request_duty(0.0f);
}

bool control_pid_enabled(void) { return pid_on; }

void control_pid_set_gains(float p, float i, float d) { kp = p; ki = i; kd = d; }
void control_pid_get_gains(float *p, float *i, float *d) { *p = kp; *i = ki; *d = kd; }
void control_pid_set_target(float counts_per_s) { pid_target = counts_per_s; }
float control_pid_target(void) { return pid_target; }

void control_step(float counts_per_s, uint32_t duration_ms) {
    printf("# step to %.0f counts/s for %lu ms\n", counts_per_s,
           (unsigned long)duration_ms);
    printf("ms,setpoint,vel,duty,current_mA\n");
    log_t0_ms = to_ms_since_boot(get_absolute_time());
    log_windows_left = duration_ms / VEL_WINDOW_TICKS;
    control_pid_enable(true);
    control_pid_set_target(counts_per_s);
}
