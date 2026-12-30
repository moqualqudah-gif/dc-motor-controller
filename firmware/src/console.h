// console.h — line-based command console over stdio (USB CDC + UART0/J4).
#pragma once

void console_init(void);   // prints banner + help
void console_poll(void);   // non-blocking; call every main-loop pass
