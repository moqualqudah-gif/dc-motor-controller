#include "encoder.h"
#include "board.h"
#include "pico/stdlib.h"
#include "hardware/gpio.h"

static volatile int32_t count;
static volatile uint8_t prev_state;
static int32_t last_sample;

// Transition table indexed by (prev_state << 2) | new_state, states = (A<<1)|B.
// +1 for the 00->01->11->10 sequence; illegal double-steps decode as 0.
// If hardware turns out to count backwards, flip the sign at the ISR — or just
// accept the convention.
static const int8_t qdec[16] = {
     0, +1, -1,  0,
    -1,  0,  0, +1,
    +1,  0,  0, -1,
     0, -1, +1,  0,
};

// NOTE: the SDK allows ONE GPIO IRQ callback per core. If another GPIO
// interrupt is ever added, it must dispatch through this function (check
// `gpio` and branch) rather than registering a second callback.
static void enc_irq(uint gpio, uint32_t events) {
    (void)gpio; (void)events;
    uint32_t all = gpio_get_all();
    uint8_t now = (uint8_t)(((all >> PIN_ENC_A) & 1u) << 1 | ((all >> PIN_ENC_B) & 1u));
    count += qdec[(prev_state << 2) | now];
    prev_state = now;
}

void encoder_init(void) {
    gpio_init(PIN_ENC_A);
    gpio_init(PIN_ENC_B);
    gpio_set_dir(PIN_ENC_A, GPIO_IN);
    gpio_set_dir(PIN_ENC_B, GPIO_IN);
    // The 12k/22k dividers drive these pins; internal pulls would load the
    // divider and eat noise margin.
    gpio_disable_pulls(PIN_ENC_A);
    gpio_disable_pulls(PIN_ENC_B);

    prev_state = (uint8_t)((gpio_get(PIN_ENC_A) << 1) | gpio_get(PIN_ENC_B));
    count = 0;
    last_sample = 0;

    gpio_set_irq_enabled_with_callback(PIN_ENC_A,
        GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, enc_irq);
    gpio_set_irq_enabled(PIN_ENC_B,
        GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
}

int32_t encoder_count(void) { return count; }

void encoder_zero(void) {
    count = 0;
    last_sample = 0;
}

int32_t encoder_take_delta(void) {
    int32_t now = count;
    int32_t d = now - last_sample;
    last_sample = now;
    return d;
}
