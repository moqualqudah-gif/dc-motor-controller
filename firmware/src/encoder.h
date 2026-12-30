// encoder.h — 4x quadrature decoder for the Pololu #4692 encoder on GP10/GP11
// (post-divider, 3.26V logic). IRQ + transition-table decode: at this motor's
// max ~11 kcounts/s this is trivial load; swap in a PIO decoder later if the
// portfolio wants it.
#pragma once
#include <stdint.h>

void    encoder_init(void);
int32_t encoder_count(void);       // signed cumulative count
void    encoder_zero(void);
int32_t encoder_take_delta(void);  // counts since the previous call (velocity window)
