#include "bridge.h"
#include "board.h"
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"

// ---------------------------------------------------------------------------
// PWM timing — hardware complementary PWM with hardware dead time.
//
// Each half-bridge uses one PWM slice in PHASE-CORRECT mode with channel B
// (LIN) output-inverted and compare_B = compare_A + DEAD_COUNTS:
//   HIN high while counter <  cmpA
//   LIN high while counter >= cmpB          (B inverted)
// The counter sweeps up 0->TOP then down TOP->0, so BOTH switching edges get
// a gap of DEAD_COUNTS counts. Compares are written as one atomic 32-bit
// store (pwm_set_both_levels), and cmpB > cmpA guarantees HIN and LIN can
// never be high together — even mid-cycle during an update.
//
// sysclk = 150 MHz (RP2350 default), clkdiv = 1:
//   f_pwm = 150 MHz / (2 * TOP) = 20 kHz
//   1 count = 6.67 ns
// ---------------------------------------------------------------------------
#define PWM_TOP             3750u
#define DEAD_COUNTS         150u   // 1.0 us dead time per switching edge
// The PWMing high side starves its bootstrap cap unless the low side conducts
// every cycle. Keep LIN on for >= 2*BOOT_REFRESH_COUNTS counts (2 us) around
// the counter apex.
#define BOOT_REFRESH_COUNTS 150u
// Max compare: this arithmetic (~92%) is tighter than the 98%
// design limit, so it wins.
#define CMP_MAX             (PWM_TOP - DEAD_COUNTS - BOOT_REFRESH_COUNTS)

// Duty slew rate and reversal pause (stop -> pause -> reverse;
// avoid hard regen braking near the INA219's 26V ceiling).
#define SLEW_PCT_PER_S      150.0f
#define REVERSE_PAUSE_MS    250

typedef enum { ST_COAST, ST_RUN_F, ST_RUN_R, ST_PAUSE } bridge_state_t;

static volatile bridge_state_t state = ST_COAST;
static volatile float duty_now;      // signed %, slewed
static volatile float duty_target;   // signed %, requested
static absolute_time_t pause_until;

static uint slice_a, slice_b;        // PWM slices for legs A and B

// --- pin helpers ------------------------------------------------------------

static void pin_sio_low(uint pin) {
    gpio_put(pin, 0);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_set_function(pin, GPIO_FUNC_SIO);
}

void bridge_gpio_safe(void) {
    // R12–R15 (100k pulldowns) hold the gates low from power-on until code
    // runs; this takes over with actively driven lows as early as possible.
    for (uint pin = PIN_HIN_A; pin <= PIN_LIN_B; pin++) {
        gpio_init(pin);          // SIO function, input, output latch 0
        gpio_put(pin, 0);
        gpio_set_dir(pin, GPIO_OUT);
    }
}

// All four gates low, PWM disconnected. Motor coasts (current, if any,
// freewheels through the FET body diodes).
static void disengage(void) {
    pin_sio_low(PIN_HIN_A);
    pin_sio_low(PIN_LIN_A);
    pin_sio_low(PIN_HIN_B);
    pin_sio_low(PIN_LIN_B);
    pwm_set_enabled(slice_a, false);
    pwm_set_enabled(slice_b, false);
}

// Engage one leg as the complementary-PWM leg, the other with its low side
// held solid on (sign-magnitude drive). Called only with duty at ~0 after a
// pause, so the first cycles run at near-zero duty — which also precharges
// the PWM leg's bootstrap cap before the high side is asked to do real work.
static void engage(bool forward) {
    uint pwm_slice   = forward ? slice_a : slice_b;
    uint pin_hin_pwm = forward ? PIN_HIN_A : PIN_HIN_B;
    uint pin_lin_pwm = forward ? PIN_LIN_A : PIN_LIN_B;
    uint pin_hin_low = forward ? PIN_HIN_B : PIN_HIN_A;
    uint pin_lin_on  = forward ? PIN_LIN_B : PIN_LIN_A;

    // Static leg first: high side off, low side on (return path).
    pin_sio_low(pin_hin_low);
    gpio_put(pin_lin_on, 1);
    gpio_set_dir(pin_lin_on, GPIO_OUT);
    gpio_set_function(pin_lin_on, GPIO_FUNC_SIO);

    // PWM leg: compares set for 0% before the pins are handed to the slice.
    pwm_set_both_levels(pwm_slice, 0, DEAD_COUNTS);
    pwm_set_counter(pwm_slice, 0);
    pwm_set_enabled(pwm_slice, true);
    gpio_set_function(pin_hin_pwm, GPIO_FUNC_PWM);
    gpio_set_function(pin_lin_pwm, GPIO_FUNC_PWM);
}

static void apply_duty(uint pwm_slice, float pct_abs) {
    uint32_t cmp = (uint32_t)(pct_abs * (float)PWM_TOP / 100.0f + 0.5f);
    if (cmp > CMP_MAX) cmp = CMP_MAX;
    pwm_set_both_levels(pwm_slice, cmp, cmp + DEAD_COUNTS);
}

// --- public API ---------------------------------------------------------------

void bridge_init(void) {
    bridge_gpio_safe();

    slice_a = pwm_gpio_to_slice_num(PIN_HIN_A);   // slice 1 (GP2/GP3)
    slice_b = pwm_gpio_to_slice_num(PIN_HIN_B);   // slice 2 (GP4/GP5)

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_phase_correct(&cfg, true);
    pwm_config_set_wrap(&cfg, PWM_TOP);
    pwm_config_set_clkdiv_int(&cfg, 1);
    pwm_config_set_output_polarity(&cfg, false, true);   // chan B (LIN) inverted
    pwm_init(slice_a, &cfg, false);                      // configured, not running
    pwm_init(slice_b, &cfg, false);

    duty_now = duty_target = 0.0f;
    state = ST_COAST;
}

void bridge_request_duty(float pct) {
    float lim = bridge_max_duty();
    if (pct >  lim) pct =  lim;
    if (pct < -lim) pct = -lim;
    duty_target = pct;
}

// Main-context e-stop. pause_until is 64-bit (not an atomic store on M33)
// and bridge_tick() reads it from IRQ context, so the bookkeeping is done
// with IRQs masked. The gate disengage itself is single GPIO writes.
void bridge_stop(void) {
    duty_target = 0.0f;
    duty_now = 0.0f;
    disengage();
    uint32_t save = save_and_disable_interrupts();
    pause_until = make_timeout_time_ms(REVERSE_PAUSE_MS);
    state = ST_PAUSE;
    restore_interrupts(save);
}

void bridge_tick(void) {
    // Slew duty_now toward duty_target (frozen at 0 while pausing).
    const float step = SLEW_PCT_PER_S / 1000.0f;
    float now = duty_now, tgt = duty_target;
    if (state != ST_PAUSE) {
        if      (now < tgt - step) now += step;
        else if (now > tgt + step) now -= step;
        else                       now  = tgt;
        duty_now = now;
    }

    switch (state) {
    case ST_COAST:
        if      (now >  0.01f) { engage(true);  state = ST_RUN_F; }
        else if (now < -0.01f) { engage(false); state = ST_RUN_R; }
        break;

    case ST_RUN_F:
        if (now <= 0.0f && tgt <= 0.0f) {
            // Reached zero (dead stop) — coast and pause before any reversal.
            disengage();
            duty_now = 0.0f;
            pause_until = make_timeout_time_ms(REVERSE_PAUSE_MS);
            state = ST_PAUSE;
        } else {
            apply_duty(slice_a, now > 0.0f ? now : 0.0f);
        }
        break;

    case ST_RUN_R:
        if (now >= 0.0f && tgt >= 0.0f) {
            disengage();
            duty_now = 0.0f;
            pause_until = make_timeout_time_ms(REVERSE_PAUSE_MS);
            state = ST_PAUSE;
        } else {
            apply_duty(slice_b, now < 0.0f ? -now : 0.0f);
        }
        break;

    case ST_PAUSE:
        if (absolute_time_diff_us(get_absolute_time(), pause_until) <= 0) {
            state = ST_COAST;   // next tick re-engages if target is nonzero
        }
        break;
    }
}

float bridge_duty(void)   { return duty_now; }
float bridge_target(void) { return duty_target; }

float bridge_max_duty(void) {
    return 100.0f * (float)CMP_MAX / (float)PWM_TOP;   // ~92%
}

const char *bridge_state_str(void) {
    switch (state) {
    case ST_COAST: return "COAST";
    case ST_RUN_F: return "FWD";
    case ST_RUN_R: return "REV";
    case ST_PAUSE: return "PAUSE";
    default:       return "?";
    }
}
