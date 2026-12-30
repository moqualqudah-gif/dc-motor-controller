// main.c — 24V brushed DC motor controller, rev A bring-up firmware.
// Board: custom PCB in ../hardware (Pico 2 / RP2350).
//
// Safety contract: the IR2101 has no interlock — this firmware is
// the interlock. Gates are driven low before anything else runs; complementary
// PWM has 1 µs hardware dead time; duty is clamped below 100% so the
// bootstrap never starves; direction changes coast + pause; a watchdog
// reboots (back into gates-low) if the firmware ever wedges.

#include "board.h"
#include "bridge.h"
#include "encoder.h"
#include "ina219.h"
#include "control.h"
#include "console.h"
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/watchdog.h"

#define WATCHDOG_MS   500
#define LED_PERIOD_MS 1000   // rung 1 heartbeat

static bool tick_1khz(struct repeating_timer *t) {
    (void)t;
    control_tick();   // velocity / PID (feeds bridge target)
    bridge_tick();    // slew + state machine + PWM compares
    return true;
}

int main(void) {
    // FIRST: all four gate GPIOs actively driven low. Until this line the
    // 100k pulldowns R12–R15 hold the gates off.
    bridge_gpio_safe();

    stdio_init_all();          // USB CDC (rungs 1–2) + UART0 on GP0/1 (J4)
    bridge_init();
    encoder_init();
    control_init();
    bool ina_ok = ina219_init();   // false is normal on USB-only power

#ifdef PICO_DEFAULT_LED_PIN
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
#endif

    struct repeating_timer timer;
    add_repeating_timer_us(-1000, tick_1khz, NULL, &timer);

    console_init();
    if (!ina_ok) printf("(INA219 not responding — expected without 24V)\n> ");

    watchdog_enable(WATCHDOG_MS, true);

    uint32_t led_last = 0;
    for (;;) {
        console_poll();
        control_poll();
        watchdog_update();

#ifdef PICO_DEFAULT_LED_PIN
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (now - led_last >= LED_PERIOD_MS / 2) {
            led_last = now;
            gpio_xor_mask(1u << PICO_DEFAULT_LED_PIN);
        }
#endif
    }
}
