// bridge.h — H-bridge gate control. The IR2101 has no shoot-through interlock;
// every safety property of the power stage is enforced here.
#pragma once
#include <stdbool.h>

// Call as the FIRST statement of main(): drives all four gate GPIOs low as
// SIO outputs before anything else runs.
void bridge_gpio_safe(void);

// Full init (safe pins + PWM slice config). Call once after bridge_gpio_safe().
void bridge_init(void);

// 1 kHz tick (IRQ context): slews duty toward target, runs the
// stop -> pause -> reverse state machine, updates PWM compares.
void bridge_tick(void);

// Request a signed duty in percent (+ = forward, - = reverse). Clamped to
// +/-bridge_max_duty(). The actual duty slews; sign changes insert a coast
// pause (gentle reversal).
void bridge_request_duty(float pct);

// Immediate coast: all four gates low NOW, target zeroed. The e-stop.
void bridge_stop(void);

float bridge_duty(void);        // current (slewed) signed duty, percent
float bridge_target(void);      // requested signed duty, percent
float bridge_max_duty(void);    // duty ceiling in percent (dead time + bootstrap math)
const char *bridge_state_str(void);
