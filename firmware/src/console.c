#include "console.h"
#include "board.h"
#include "bridge.h"
#include "encoder.h"
#include "ina219.h"
#include "control.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"

#define LINE_MAX 96

static char line[LINE_MAX];
static int  line_len;

static void print_help(void) {
    printf(
        "commands:\n"
        "  help              this text\n"
        "  stat              uptime, bridge state, duty, encoder, velocity, INA219\n"
        "  scan              I2C bus scan (rung 4: expect ACK at 0x40)\n"
        "  enc               encoder count (rung 5: hand-twist the shaft)\n"
        "  enc zero          reset count to 0\n"
        "  cur               INA219 current / bus voltage / power\n"
        "  pwm <pct>         signed open-loop duty, e.g. 'pwm 15' / 'pwm -20'\n"
        "                    (slew-limited; sign change coasts + pauses first)\n"
        "  stop              IMMEDIATE coast — all gates low now\n"
        "  pid on|off        velocity PID enable/disable\n"
        "  pid kp|ki|kd <v>  set a gain\n"
        "  pid vel <c/s>     velocity setpoint, counts/s (1920 counts = 1 output rev)\n"
        "  step <c/s> [ms]   PID step + CSV log (default 1500 ms)\n");
}

static void print_stat(void) {
    printf("uptime   %lu ms\n", (unsigned long)to_ms_since_boot(get_absolute_time()));
    printf("bridge   %s  duty %.1f%%  target %.1f%%  (max %.1f%%)\n",
           bridge_state_str(), bridge_duty(), bridge_target(), bridge_max_duty());
    printf("encoder  %ld counts  vel %.0f counts/s (%.1f output RPM)\n",
           (long)encoder_count(), control_velocity(),
           control_velocity() * 60.0f / (float)ENC_COUNTS_PER_OUTPUT_REV);
    float kp, ki, kd;
    control_pid_get_gains(&kp, &ki, &kd);
    printf("pid      %s  target %.0f c/s  kp %.4f ki %.4f kd %.4f\n",
           control_pid_enabled() ? "ON" : "off", control_pid_target(), kp, ki, kd);
    float ma, mv;
    // Lazy re-init: the INA219 only ACKs once 24V is up, which usually
    // happens after boot (rung 3), so retry here just like 'cur' does.
    if ((ina219_ok() || ina219_init()) &&
        ina219_read_current_ma(&ma) && ina219_read_bus_mv(&mv)) {
        printf("ina219   %.1f mA  bus %.2f V%s\n", ma, mv / 1000.0f,
               ina219_overflow() ? "  [OVF! >3.28A — reading invalid]" : "");
    } else {
        printf("ina219   not responding (rung 4 not passed yet?)\n");
    }
}

static void print_cur(void) {
    if (!ina219_ok() && !ina219_init()) {
        printf("INA219 no ACK at 0x%02X — run 'scan'; check R10/R11, U6 pin 1\n",
               INA219_ADDR);
        return;
    }
    float ma, mv, uv, mw;
    if (ina219_read_current_ma(&ma) && ina219_read_bus_mv(&mv) &&
        ina219_read_shunt_uv(&uv) && ina219_read_power_mw(&mw)) {
        printf("current %.1f mA   bus %.2f V   shunt %.0f uV   power %.0f mW\n",
               ma, mv / 1000.0f, uv, mw);
        if (ina219_overflow())
            printf("  ^ OVF flag set — current register saturated (>3.28A), "
                   "values invalid\n");
    } else {
        printf("read failed\n");
    }
}

static void handle_line(char *s) {
    char *cmd = strtok(s, " \t");
    if (!cmd) return;
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");

    if (!strcmp(cmd, "help")) {
        print_help();
    } else if (!strcmp(cmd, "stat")) {
        print_stat();
    } else if (!strcmp(cmd, "scan")) {
        printf("scanning i2c1 (GP%d SDA / GP%d SCL)...\n", PIN_I2C_SDA, PIN_I2C_SCL);
        ina219_bus_scan();
    } else if (!strcmp(cmd, "enc")) {
        if (a1 && !strcmp(a1, "zero")) {
            encoder_zero();
            printf("encoder zeroed\n");
        } else {
            printf("%ld counts\n", (long)encoder_count());
        }
    } else if (!strcmp(cmd, "cur")) {
        print_cur();
    } else if (!strcmp(cmd, "pwm")) {
        if (!a1) { printf("usage: pwm <signed pct>\n"); return; }
        if (control_pid_enabled()) {
            control_pid_enable(false);
            printf("(pid disabled)\n");
        }
        float pct = strtof(a1, NULL);
        bridge_request_duty(pct);
        printf("duty target %.1f%% (slewing)\n", bridge_target());
    } else if (!strcmp(cmd, "stop")) {
        control_pid_enable(false);
        bridge_stop();
        printf("STOP — coasting\n");
    } else if (!strcmp(cmd, "pid")) {
        float kp, ki, kd;
        control_pid_get_gains(&kp, &ki, &kd);
        if      (!a1)                 printf("usage: pid on|off|kp|ki|kd|vel ...\n");
        else if (!strcmp(a1, "on"))  { control_pid_enable(true);  printf("pid ON\n"); }
        else if (!strcmp(a1, "off")) { control_pid_enable(false); printf("pid off, duty 0\n"); }
        else if (!strcmp(a1, "vel") && a2) {
            control_pid_set_target(strtof(a2, NULL));
            printf("target %.0f counts/s\n", control_pid_target());
        }
        else if (!strcmp(a1, "kp") && a2) control_pid_set_gains(strtof(a2, NULL), ki, kd);
        else if (!strcmp(a1, "ki") && a2) control_pid_set_gains(kp, strtof(a2, NULL), kd);
        else if (!strcmp(a1, "kd") && a2) control_pid_set_gains(kp, ki, strtof(a2, NULL));
        else printf("usage: pid on|off|kp|ki|kd|vel ...\n");
    } else if (!strcmp(cmd, "step")) {
        if (!a1) { printf("usage: step <counts/s> [ms]\n"); return; }
        uint32_t ms = a2 ? (uint32_t)atoi(a2) : 1500;
        control_step(strtof(a1, NULL), ms);
    } else {
        printf("? '%s' — try 'help'\n", cmd);
    }
}

void console_init(void) {
    line_len = 0;
    printf("\nmotor_fw — rev A bring-up console ('help' for commands)\n");
    printf("gates held LOW since boot; bridge %s\n> ", bridge_state_str());
}

void console_poll(void) {
    // Bounded so a large paste can't hold the main loop here past the
    // watchdog deadline; leftovers are drained on the next pass.
    for (int budget = 256; budget > 0; budget--) {
        int c = getchar_timeout_us(0);
        if (c == PICO_ERROR_TIMEOUT) return;
        if (c == '\r' || c == '\n') {
            putchar('\n');
            line[line_len] = '\0';
            handle_line(line);
            line_len = 0;
            printf("> ");
        } else if (c == 0x7F || c == '\b') {
            if (line_len > 0) { line_len--; printf("\b \b"); }
        } else if (line_len < LINE_MAX - 1 && c >= 0x20 && c < 0x7F) {
            line[line_len++] = (char)c;
            putchar(c);
        }
    }
}
