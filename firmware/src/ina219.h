// ina219.h — INA219 high-side current monitor (U6, addr 0x40, 10mΩ shunt R9).
// Calibration: Current_LSB = 0.1 mA/bit ->
// CAL = 0.04096 / (0.0001 * 0.01) = 40960 (0xA000); Power_LSB = 2 mW/bit;
// full scale ±3.2767 A. PGA ÷1 (±40 mV > 30 mV at 3A stall).
#pragma once
#include <stdbool.h>
#include <stdint.h>

bool  ina219_init(void);          // config + calibration; false if no ACK
bool  ina219_ok(void);            // did the last init succeed?
bool  ina219_read_current_ma(float *ma);
bool  ina219_read_bus_mv(float *mv);
bool  ina219_read_shunt_uv(float *uv);
bool  ina219_read_power_mw(float *mw);
bool  ina219_overflow(void);      // OVF flag: current register saturated (±3.28A)

// I2C bus scan for bring-up rung 4. Prints found addresses; returns count.
int   ina219_bus_scan(void);
