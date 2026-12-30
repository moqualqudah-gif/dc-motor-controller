#include "ina219.h"
#include "board.h"
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"

// Registers (TI SBOS448)
#define REG_CONFIG   0x00
#define REG_SHUNT    0x01
#define REG_BUS      0x02
#define REG_POWER    0x03
#define REG_CURRENT  0x04
#define REG_CALIB    0x05

// Config: BRNG=1 (32V bus range — the bus sits at 24V), PGA=÷1 (±40 mV),
// BADC/SADC 12-bit single sample, mode = shunt+bus continuous.
#define CONFIG_VALUE 0x219F
#define CALIB_VALUE  0xA000    // 40960 -> 0.1 mA/LSB with the 10 mΩ shunt

// As wired, load current flows IN+ (24V side) -> IN-, so positive readings are
// correct. If the hardware disagrees, set to -1.0f — never rewire.
#define CURRENT_SIGN 1.0f

#define I2C_TIMEOUT_US 2000

static bool inited = false;

static bool reg_write(uint8_t reg, uint16_t val) {
    uint8_t buf[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF) };
    return i2c_write_timeout_us(I2C_BUS, INA219_ADDR, buf, 3, false,
                                I2C_TIMEOUT_US) == 3;
}

static bool reg_read(uint8_t reg, uint16_t *val) {
    uint8_t buf[2];
    if (i2c_write_timeout_us(I2C_BUS, INA219_ADDR, &reg, 1, true,
                             I2C_TIMEOUT_US) != 1) return false;
    if (i2c_read_timeout_us(I2C_BUS, INA219_ADDR, buf, 2, false,
                            I2C_TIMEOUT_US) != 2) return false;
    *val = (uint16_t)((buf[0] << 8) | buf[1]);
    return true;
}

bool ina219_init(void) {
    static bool bus_ready = false;
    if (!bus_ready) {
        i2c_init(I2C_BUS, I2C_BAUD);
        gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
        gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
        // Board provides 4.7k pullups (R10/R11); no internal pulls needed.
        bus_ready = true;
    }
    inited = reg_write(REG_CONFIG, CONFIG_VALUE) &&
             reg_write(REG_CALIB, CALIB_VALUE);
    return inited;
}

bool ina219_ok(void) { return inited; }

bool ina219_read_current_ma(float *ma) {
    uint16_t raw;
    if (!reg_read(REG_CURRENT, &raw)) return false;
    *ma = CURRENT_SIGN * (int16_t)raw * 0.1f;
    return true;
}

bool ina219_read_bus_mv(float *mv) {
    uint16_t raw;
    if (!reg_read(REG_BUS, &raw)) return false;
    *mv = (float)(raw >> 3) * 4.0f;   // 4 mV/LSB, bits 15..3
    return true;
}

// Math Overflow Flag (bus register bit 0). With CAL=0xA000 the current
// register saturates at ±3.2767A — a stall transient on this ~3A-stall motor
// can exceed that, and current/power reads are garbage while OVF is set.
bool ina219_overflow(void) {
    uint16_t raw;
    if (!reg_read(REG_BUS, &raw)) return false;
    return (raw & 0x0001) != 0;
}

bool ina219_read_shunt_uv(float *uv) {
    uint16_t raw;
    if (!reg_read(REG_SHUNT, &raw)) return false;
    *uv = (int16_t)raw * 10.0f;       // 10 µV/LSB
    return true;
}

bool ina219_read_power_mw(float *mw) {
    uint16_t raw;
    if (!reg_read(REG_POWER, &raw)) return false;
    *mw = raw * 2.0f;                 // Power_LSB = 20 * Current_LSB = 2 mW
    return true;
}

int ina219_bus_scan(void) {
    int found = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        uint8_t rx;
        if (i2c_read_timeout_us(I2C_BUS, addr, &rx, 1, false,
                                I2C_TIMEOUT_US) >= 0) {
            printf("  ACK at 0x%02X%s\n", addr,
                   addr == INA219_ADDR ? "  <- INA219 (expected)" : "");
            found++;
        }
    }
    if (!found) printf("  no devices found (check R10/R11, U6 orientation)\n");
    return found;
}
