// board.h — pin map and board constants for the rev-A motor controller.
// Matches the rev A schematic. Do not edit without a board revision.
#pragma once

// UART console (J4: pin1=TX, pin2=RX, pin3=GND). uart0 default pins.
#define PIN_UART_TX   0
#define PIN_UART_RX   1

// H-bridge gate-driver inputs (IR2101 — non-inverting, NO interlock:
// firmware IS the interlock).
#define PIN_HIN_A     2   // U3 HIN — bridge A high side   (PWM slice 1, chan A)
#define PIN_LIN_A     3   // U3 LIN — bridge A low side    (PWM slice 1, chan B)
#define PIN_HIN_B     4   // U4 HIN — bridge B high side   (PWM slice 2, chan A)
#define PIN_LIN_B     5   // U4 LIN — bridge B low side    (PWM slice 2, chan B)

// I2C1 to INA219 (4.7k pullups on board — R10/R11)
#define PIN_I2C_SDA   6
#define PIN_I2C_SCL   7
#define I2C_BUS       i2c1
#define I2C_BAUD      100000      // conservative for bring-up; 400k later if clean

// Quadrature encoder, post-divider (12k/22k -> 3.26V logic)
#define PIN_ENC_A     10
#define PIN_ENC_B     11

// INA219 (U6): A0=A1=GND -> 0x40. SOIC-8 AIDR variant (pin map verified vs TI DS).
#define INA219_ADDR   0x40

// Encoder scale: Pololu #4692 = 64 CPR at the MOTOR shaft, 30:1 gearbox.
#define ENC_COUNTS_PER_MOTOR_REV   64
#define ENC_COUNTS_PER_OUTPUT_REV  1920   // 64 * 30
