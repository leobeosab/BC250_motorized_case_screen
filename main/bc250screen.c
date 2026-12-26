#include <ctype.h>
#include <fcntl.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#define LINE_BUF_SIZE   64

static const char *TAG = "bc250";

#define MIN_RPM         1.0f
#define MAX_RPM         ((float)CONFIG_BC250_MAX_RPM)

static const gpio_num_t MOTOR_PINS[4] = {
    (gpio_num_t)CONFIG_BC250_IN1_GPIO,
    (gpio_num_t)CONFIG_BC250_IN2_GPIO,
    (gpio_num_t)CONFIG_BC250_IN3_GPIO,
    (gpio_num_t)CONFIG_BC250_IN4_GPIO,
};

/* Half-step sequence: bit 3 -> IN1 ... bit 0 -> IN4. */
static const uint8_t HALF_STEP_SEQ[8] = {
    0b1000, 0b1100, 0b0100, 0b0110,
    0b0010, 0b0011, 0b0001, 0b1001,
};

static const long STEPS_PER_REV = CONFIG_BC250_STEPS_PER_REV;

static long position;               /* current position in half-steps */
static long target;                 /* where we are heading */
static int phase;                   /* index into HALF_STEP_SEQ, 0..7 */
static uint32_t step_interval_us;
static int64_t last_step_us;

static char line_buf[LINE_BUF_SIZE];
static size_t line_len;
static bool line_overflow;

static void reply(const char *fmt, ...)
{
    char buf[160];
    va_list args;

    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (len <= 0) {
        return;
    }

    size_t n = (size_t)len < sizeof(buf) ? (size_t)len : sizeof(buf) - 1;
    write(STDOUT_FILENO, buf, n);
}

static void apply_phase(uint8_t mask)
{
    for (int i = 0; i < 4; i++) {
        gpio_set_level(MOTOR_PINS[i], (mask >> (3 - i)) & 1);
    }
}

static void set_rpm(float rpm)
{
    if (rpm < MIN_RPM) {
        rpm = MIN_RPM;
    }
    if (rpm > MAX_RPM) {
        rpm = MAX_RPM;
    }

    float interval = 60000000.0f / (rpm * (float)STEPS_PER_REV);
    step_interval_us = (uint32_t)lroundf(interval);
    if (step_interval_us < 1) {
        step_interval_us = 1;
    }

    reply("Speed: %.1f rpm (%lu us/step)\n", rpm, (unsigned long)step_interval_us);
}

static char *trim(char *s)
{
    while (isspace((unsigned char)*s)) {
        s++;
    }

    char *end = s + strlen(s);
    while (end > s && isspace((unsigned char)end[-1])) {
        *--end = '\0';
    }

    return s;
}

static void handle_command(char *cmd)
{
    cmd = trim(cmd);
    if (*cmd == '\0') {
        return;
    }

    if (strncmp(cmd, "rpm", 3) == 0 &&
        (cmd[3] == '\0' || isspace((unsigned char)cmd[3]))) {
        char *endptr;
        float rpm = strtof(cmd + 3, &endptr);
        if (endptr == cmd + 3) {
            reply("Usage: rpm <1-%d>\n", CONFIG_BC250_MAX_RPM);
            return;
        }
        set_rpm(rpm);
        return;
    }

    if (strcmp(cmd, "home") == 0) {
        target = 0;
        reply("Moving to %ld\n", target);
        return;
    }

    char *endptr;
    float degrees = strtof(cmd, &endptr);
    while (isspace((unsigned char)*endptr)) {
        endptr++;
    }
    if (endptr == cmd || *endptr != '\0') {
        reply("Unknown command: %s\n", cmd);
        return;
    }

    target += lroundf(degrees * (float)STEPS_PER_REV / 360.0f);
    reply("Moving to %ld\n", target);
}

static void poll_serial(void)
{
    uint8_t buf[32];
    int n;

    while ((n = read(STDIN_FILENO, buf, sizeof(buf))) > 0) {
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];

            if (c == '\r' || c == '\n') {
                if (line_overflow) {
                    line_overflow = false;
                    line_len = 0;
                    continue;
                }
                if (line_len > 0) {
                    line_buf[line_len] = '\0';
                    handle_command(line_buf);
                    line_len = 0;
                }
            } else if (!line_overflow) {
                if (line_len + 1 < sizeof(line_buf)) {
                    line_buf[line_len++] = c;
                } else {
                    line_overflow = true;
                }
            }
        }
    }
}

static void motor_init(void)
{
    const gpio_config_t output_config = {
        .pin_bit_mask = (1ULL << CONFIG_BC250_IN1_GPIO) |
                        (1ULL << CONFIG_BC250_IN2_GPIO) |
                        (1ULL << CONFIG_BC250_IN3_GPIO) |
                        (1ULL << CONFIG_BC250_IN4_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&output_config));
    apply_phase(0);
}

static void serial_init(void)
{
    /* Use the configured ESP-IDF console (UART, USB Serial/JTAG or USB CDC)
     * via stdin/stdout instead of hardcoding a UART port. */
    int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags >= 0) {
        fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    }
}

static void step_once(void)
{
    int dir = target > position ? 1 : -1;

    phase = (phase + dir + 8) % 8;
    apply_phase(HALF_STEP_SEQ[phase]);
    position += dir;

    if (position == target) {
#ifdef CONFIG_BC250_HOLD_CURRENT
        /* Leave the last phase energised to hold the shaft. */
#else
        apply_phase(0);    /* cut the current so the motor doesn't heat up */
#endif
        reply("Arrived at %ld (%.1f\u00b0)\n", position,
              (double)position * 360.0 / (double)STEPS_PER_REV);
    }
}

void app_main(void)
{
    serial_init();
    motor_init();

    ESP_LOGI(TAG, "BC250 stepper controller starting (IN1=%d IN2=%d IN3=%d IN4=%d, %ld steps/rev)",
             CONFIG_BC250_IN1_GPIO, CONFIG_BC250_IN2_GPIO,
             CONFIG_BC250_IN3_GPIO, CONFIG_BC250_IN4_GPIO, STEPS_PER_REV);

    set_rpm((float)CONFIG_BC250_DEFAULT_RPM);
    last_step_us = esp_timer_get_time() - (int64_t)step_interval_us;

    reply("Commands: <degrees> | rpm <1-%d> | home\n", CONFIG_BC250_MAX_RPM);

    while (1) {
        poll_serial();

        int64_t now = esp_timer_get_time();
        if (position != target &&
            now - last_step_us >= (int64_t)step_interval_us) {
            last_step_us = now;
            step_once();
        }

        if (position == target) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        int64_t remaining = last_step_us + (int64_t)step_interval_us - esp_timer_get_time();
        if (remaining <= 0) {
            continue;
        }

        /* Sleep for the coarse part of the wait, then spin for the final
         * millisecond or two so step timing does not depend on the tick rate. */
        if (remaining > 2000) {
            uint32_t sleep_ms = (uint32_t)((remaining - 1000) / 1000);
            if (sleep_ms > 0) {
                vTaskDelay(pdMS_TO_TICKS(sleep_ms));
                continue;
            }
        }

        if (remaining > 1000) {
            esp_rom_delay_us((uint32_t)(remaining - 500));
        } else {
            esp_rom_delay_us((uint32_t)remaining);
        }
    }
}
