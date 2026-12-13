#define _POSIX_C_SOURCE 200809L

#include "vehicle_hw.h"

#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <linux/gpio.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

enum {
    ENCODER_A = 5,
    ENCODER_B = 6,
    ENCODER_SWITCH = 13,
    BUZZER = 17,
    BUZZER_HZ = 2000,
    HEADLIGHT = 18,
    ULTRASONIC_TRIGGER = 23,
    ULTRASONIC_ECHO = 24,
    LCD_ADDR = 0x27,
    ADC_ADDR = 0x48,
    MPU_ADDR = 0x68,
    MPU_WHO_AM_I = 0x75,
    LCD_COLUMNS = 16,
    LCD_RS = 1,
    LCD_ENABLE = 4,
    LCD_BACKLIGHT = 8,
};

/* Line-value bit numbers are positions in a line request, not GPIO offsets. */
enum {
    OUTPUT_LED = 1,
    OUTPUT_BUZZER = 2,
    OUTPUT_TRIGGER = 4,
    OUTPUT_ALL = OUTPUT_LED | OUTPUT_BUZZER | OUTPUT_TRIGGER,
};

static const char i2c_path[] = "/dev/i2c-1";
static const uint64_t echo_timeout_ns = UINT64_C(30000000);

struct VehicleHw {
    int bus;
    int outputs;
    int inputs;
    pthread_t tone_thread;
    atomic_bool tone_enabled;
    int tone_error;
    Encoder *encoder;
    uint64_t trigger_ns;
    uint64_t echo_start_ns;
    char lcd_text[2][LCD_COLUMNS];
};

static uint64_t monotonic_ns(void)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (uint64_t)now.tv_sec * UINT64_C(1000000000) + (uint64_t)now.tv_nsec;
}

static void delay_us(long microseconds)
{
    struct timespec delay = {
        .tv_sec = microseconds / 1000000,
        .tv_nsec = microseconds % 1000000 * 1000,
    };
    while (nanosleep(&delay, &delay) < 0 && errno == EINTR) {
    }
}

static int find_gpio_chip(char *path, size_t path_size)
{
    glob_t devices = {0};
    int result = glob("/dev/gpiochip*", 0, NULL, &devices);
    int status = result == GLOB_NOSPACE ? ENOMEM : ENODEV;

    for (size_t i = 0; result == 0 && i < devices.gl_pathc; ++i) {
        int fd = open(devices.gl_pathv[i], O_RDONLY | O_CLOEXEC);
        struct gpiochip_info info = {0};
        if (fd < 0) {
            if (errno == EACCES)
                status = errno;
            continue;
        }
        if (ioctl(fd, GPIO_GET_CHIPINFO_IOCTL, &info) == 0 &&
            info.lines > ULTRASONIC_ECHO &&
            (strcmp(info.label, "pinctrl-rp1") == 0 ||
             strcmp(info.label, "pinctrl-bcm2711") == 0 ||
             strcmp(info.label, "pinctrl-bcm2835") == 0)) {
            if (path != NULL)
                snprintf(path, path_size, "%s", devices.gl_pathv[i]);
            globfree(&devices);
            return fd;
        }
        close(fd);
    }
    globfree(&devices);
    errno = status;
    return -1;
}

static int open_bus(void)
{
    int fd = open(i2c_path, O_RDWR | O_CLOEXEC);
    if (fd < 0)
        return -1;

    unsigned long functions = 0;
    int result = ioctl(fd, I2C_FUNCS, &functions);
    if (result < 0 || (functions & I2C_FUNC_I2C) == 0) {
        int error = result < 0 ? errno : EOPNOTSUPP;
        close(fd);
        errno = error;
        return -1;
    }
    return fd;
}

static int i2c_transfer(int bus, struct i2c_msg *messages, unsigned count)
{
    struct i2c_rdwr_ioctl_data transfer = {.msgs = messages, .nmsgs = count};
    int result = ioctl(bus, I2C_RDWR, &transfer);
    if (result < 0)
        return -1;
    if ((unsigned)result != count) {
        errno = EIO;
        return -1;
    }
    return 0;
}

static int i2c_bytes(int bus, unsigned address, unsigned flags,
                     uint8_t *data, unsigned length)
{
    struct i2c_msg message = {
        .addr = address, .flags = flags, .len = length, .buf = data,
    };
    return i2c_transfer(bus, &message, 1);
}

static int i2c_read_after_write(int bus, unsigned address, uint8_t command,
                                uint8_t *data, unsigned length)
{
    struct i2c_msg messages[] = {
        {.addr = address, .len = 1, .buf = &command},
        {.addr = address, .flags = I2C_M_RD, .len = length, .buf = data},
    };
    return i2c_transfer(bus, messages, 2);
}

static int write_register(int bus, unsigned address, uint8_t reg, uint8_t value)
{
    uint8_t pair[] = {reg, value};
    return i2c_bytes(bus, address, 0, pair, sizeof pair);
}

static int check_gpio_line(int chip, unsigned offset, FILE *out)
{
    struct gpio_v2_line_info info = {.offset = offset};
    if (ioctl(chip, GPIO_V2_GET_LINEINFO_IOCTL, &info) < 0) {
        fprintf(out, "  GPIO%u: %s\n", offset, strerror(errno));
        return -1;
    }
    if (info.flags & GPIO_V2_LINE_FLAG_USED) {
        fprintf(out, "  GPIO%u: in use (%s)\n", offset, info.consumer);
        return -1;
    }
    return 0;
}

static int probe_devices(int bus, FILE *out, const char **failed_device)
{
    const unsigned addresses[] = {LCD_ADDR, ADC_ADDR, MPU_ADDR};
    const char *const names[] = {"LCD1602", "PCF8591", "MPU6050"};
    int first_error = 0;

    for (size_t i = 0; i < sizeof addresses / sizeof *addresses; ++i) {
        uint8_t value = 0;
        int result = addresses[i] == MPU_ADDR
            ? i2c_read_after_write(bus, MPU_ADDR, MPU_WHO_AM_I, &value, 1)
            : i2c_bytes(bus, addresses[i], I2C_M_RD, &value, 1);
        if (result == 0 && addresses[i] == MPU_ADDR && value != MPU_ADDR) {
            if (out != NULL)
                fprintf(out, "  MPU6050 0x%02x: wrong WHO_AM_I value 0x%02x\n",
                        MPU_ADDR, value);
            errno = ENODEV;
            result = -1;
        } else if (out != NULL) {
            fprintf(out, "  %s 0x%02x: %s\n", names[i], addresses[i],
                    result == 0 ? "responds" : strerror(errno));
        }
        if (result < 0 && first_error == 0) {
            first_error = errno;
            if (failed_device != NULL)
                *failed_device = names[i];
        }
    }
    if (first_error != 0) {
        errno = first_error;
        return -1;
    }
    return 0;
}

int vehicle_hw_check(FILE *out)
{
    int result = 0;
    char path[64];
    int chip = find_gpio_chip(path, sizeof path);
    if (chip < 0) {
        fprintf(out, "GPIO: %s\n", strerror(errno));
        result = -1;
    } else {
        const unsigned offsets[] = {ENCODER_A, ENCODER_B, ENCODER_SWITCH,
                                   BUZZER, HEADLIGHT, ULTRASONIC_TRIGGER,
                                   ULTRASONIC_ECHO};
        fprintf(out, "GPIO: opened %s\n", path);
        for (size_t i = 0; i < sizeof offsets / sizeof *offsets; ++i) {
            if (check_gpio_line(chip, offsets[i], out) < 0)
                result = -1;
        }
        close(chip);
    }

    int bus = open_bus();
    if (bus < 0) {
        fprintf(out, "I2C: cannot open %s: %s\n", i2c_path, strerror(errno));
        return -1;
    }
    fprintf(out, "I2C: opened %s\n", i2c_path);
    if (probe_devices(bus, out, NULL) < 0)
        result = -1;
    close(bus);
    return result;
}

static int claim_outputs(int chip, bool led_active_low, bool buzzer_active_low)
{
    struct gpio_v2_line_request request = {
        .offsets = {HEADLIGHT, BUZZER, ULTRASONIC_TRIGGER},
        .consumer = "vehicle-sensor outputs",
        .config = {
            .flags = GPIO_V2_LINE_FLAG_OUTPUT,
            .num_attrs = 1,
            .attrs = {{
                .attr = {.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES, .values = 0},
                .mask = OUTPUT_ALL,
            }},
        },
        .num_lines = 3,
    };
    uint64_t active_low_mask = (led_active_low ? OUTPUT_LED : 0) |
                               (buzzer_active_low ? OUTPUT_BUZZER : 0);
    if (active_low_mask != 0) {
        request.config.attrs[1] = (struct gpio_v2_line_config_attribute){
            .attr = {
                .id = GPIO_V2_LINE_ATTR_ID_FLAGS,
                .flags = GPIO_V2_LINE_FLAG_OUTPUT | GPIO_V2_LINE_FLAG_ACTIVE_LOW,
            },
            .mask = active_low_mask,
        };
        request.config.num_attrs = 2;
    }
    if (ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &request) < 0)
        return -1;
    return request.fd;
}

int vehicle_hw_counts(VehicleHw *hw, int64_t *position, uint64_t *total)
{
    return encoder_read(hw->encoder, position, total, NULL);
}

static int claim_echo(int chip)
{
    struct gpio_v2_line_request request = {
        .offsets = {ULTRASONIC_ECHO}, .num_lines = 1, .consumer = "vehicle-echo",
        .config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN |
                        GPIO_V2_LINE_FLAG_EDGE_RISING | GPIO_V2_LINE_FLAG_EDGE_FALLING,
    };
    if (ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &request) < 0)
        return -1;

    int flags = fcntl(request.fd, F_GETFL);
    if (flags < 0 || fcntl(request.fd, F_SETFL, flags | O_NONBLOCK) < 0) {
        int error = errno;
        close(request.fd);
        errno = error;
        return -1;
    }
    return request.fd;
}

static int set_outputs(VehicleHw *hw, uint64_t mask, bool on)
{
    struct gpio_v2_line_values value = {.mask = mask, .bits = on ? mask : 0};
    return ioctl(hw->outputs, GPIO_V2_LINE_SET_VALUES_IOCTL, &value);
}

int vehicle_hw_set_led(VehicleHw *hw, bool on)
{
    return set_outputs(hw, OUTPUT_LED, on);
}

/* 无源蜂鸣器需要音频方波。主循环控制响停节奏，线程只在鸣响时运行。 */
static void *play_tone(void *argument)
{
    VehicleHw *hw = argument;
    const uint64_t half_period_ns = UINT64_C(1000000000) / (2 * BUZZER_HZ);
    uint64_t next = monotonic_ns();
    bool level = true;

    while (atomic_load(&hw->tone_enabled)) {
        if (set_outputs(hw, OUTPUT_BUZZER, level) < 0) {
            hw->tone_error = errno;
            break;
        }
        level = !level;
        next += half_period_ns;
        /* 用绝对时间控制音高。调度延误时跳过已错过的边沿，避免连续补发。 */
        const uint64_t now = monotonic_ns();
        if (next <= now)
            next = now + half_period_ns;
        const struct timespec deadline = {
            .tv_sec = next / 1000000000,
            .tv_nsec = next % 1000000000,
        };
        int rc;
        do {
            rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, NULL);
        } while (rc == EINTR);
        if (rc != 0) {
            hw->tone_error = rc;
            break;
        }
    }
    if (set_outputs(hw, OUTPUT_BUZZER, false) < 0 && hw->tone_error == 0)
        hw->tone_error = errno;
    return NULL;
}

int vehicle_hw_set_buzzer(VehicleHw *hw, bool on)
{
    if (atomic_exchange(&hw->tone_enabled, on) == on)
        return 0;

    int rc;
    if (on) {
        hw->tone_error = 0;
        rc = pthread_create(&hw->tone_thread, NULL, play_tone, hw);
        if (rc != 0)
            atomic_store(&hw->tone_enabled, false);
    } else {
        rc = pthread_join(hw->tone_thread, NULL);
        if (rc == 0)
            rc = hw->tone_error;
    }
    if (rc != 0) {
        errno = rc;
        return -1;
    }
    return 0;
}

static void lcd_pack_nibble(uint8_t **output, unsigned nibble, bool data)
{
    uint8_t value = (nibble << 4) | LCD_BACKLIGHT | (data ? LCD_RS : 0);
    *(*output)++ = value;
    *(*output)++ = value | LCD_ENABLE;
    *(*output)++ = value;
}

static void lcd_pack_byte(uint8_t **output, uint8_t value, bool data)
{
    lcd_pack_nibble(output, value >> 4, data);
    lcd_pack_nibble(output, value & 0x0f, data);
}

static int lcd_nibble(int bus, unsigned nibble)
{
    uint8_t data[3];
    uint8_t *pos = data;
    lcd_pack_nibble(&pos, nibble, false);
    return i2c_bytes(bus, LCD_ADDR, 0, data, sizeof data);
}

static int lcd_command(int bus, uint8_t command)
{
    uint8_t data[6];
    uint8_t *pos = data;
    lcd_pack_byte(&pos, command, false);
    return i2c_bytes(bus, LCD_ADDR, 0, data, sizeof data);
}

static int lcd_init(VehicleHw *hw)
{
    const long sequence_delay_us[] = {5000, 150, 150};
    delay_us(50000);
    for (size_t i = 0; i < sizeof sequence_delay_us / sizeof *sequence_delay_us; ++i) {
        if (lcd_nibble(hw->bus, 3) < 0)
            return -1;
        delay_us(sequence_delay_us[i]);
    }
    if (lcd_nibble(hw->bus, 2) < 0 ||
        lcd_command(hw->bus, 0x28) < 0 ||
        lcd_command(hw->bus, 0x08) < 0 ||
        lcd_command(hw->bus, 0x01) < 0)
        return -1;
    delay_us(2000);
    if (lcd_command(hw->bus, 0x06) < 0 || lcd_command(hw->bus, 0x0c) < 0)
        return -1;
    memset(hw->lcd_text, ' ', sizeof hw->lcd_text);
    return 0;
}

static int lcd_show_row(VehicleHw *hw, unsigned row, const char *text)
{
    char padded[LCD_COLUMNS];
    memset(padded, ' ', sizeof padded);
    memcpy(padded, text, strnlen(text, sizeof padded));

    unsigned first = 0;
    while (first < LCD_COLUMNS && padded[first] == hw->lcd_text[row][first])
        ++first;
    if (first == LCD_COLUMNS)
        return 0;

    unsigned end = LCD_COLUMNS;
    while (end > first && padded[end - 1] == hw->lcd_text[row][end - 1])
        --end;

    /* Each display byte takes two nibbles and three expander writes per nibble. */
    uint8_t data[(LCD_COLUMNS + 1) * 6];
    uint8_t *pos = data;
    lcd_pack_byte(&pos, 0x80 + 0x40 * row + first, false);
    for (unsigned col = first; col < end; ++col)
        lcd_pack_byte(&pos, (uint8_t)padded[col], true);
    if (i2c_bytes(hw->bus, LCD_ADDR, 0, data, (unsigned)(pos - data)) < 0)
        return -1;
    memcpy(hw->lcd_text[row], padded, sizeof padded);
    return 0;
}

int vehicle_hw_show(VehicleHw *hw, const char *first, const char *second)
{
    if (lcd_show_row(hw, 0, first) < 0)
        return -1;
    return lcd_show_row(hw, 1, second);
}

static int adc_read(int bus, uint8_t channel, int *sample)
{
    uint8_t data[2];
    if (i2c_read_after_write(bus, ADC_ADDR, channel, data, sizeof data) < 0)
        return -1;
    /* The first returned byte contains the previous conversion. */
    *sample = data[1];
    return 0;
}

int vehicle_hw_read_analog(VehicleHw *hw, int *rain, int *light)
{
    int wetness;
    int brightness;
    if (adc_read(hw->bus, 0, &wetness) < 0 ||
        adc_read(hw->bus, 1, &brightness) < 0)
        return -1;
    *rain = wetness;
    *light = brightness;
    return 0;
}

static int mpu_init(int bus)
{
    if (write_register(bus, MPU_ADDR, 0x6b, 0) < 0)
        return -1;
    delay_us(50000);
    return write_register(bus, MPU_ADDR, 0x1c, 0);
}

int vehicle_hw_read_acceleration(VehicleHw *hw, double acceleration[3])
{
    uint8_t data[6];
    if (i2c_read_after_write(hw->bus, MPU_ADDR, 0x3b, data, sizeof data) < 0)
        return -1;
    for (unsigned axis = 0; axis < 3; ++axis) {
        unsigned raw = ((unsigned)data[2 * axis] << 8) | data[2 * axis + 1];
        int sample = (int)raw - (raw >= 0x8000 ? 0x10000 : 0);
        acceleration[axis] = sample / 16384.0;
    }
    return 0;
}

VehicleHw *vehicle_hw_open(bool led_active_low, bool buzzer_active_low,
                           char *error, size_t error_size)
{
    const char *stage = "allocating hardware state";
    int chip = -1;
    VehicleHw *hw = calloc(1, sizeof *hw);
    if (hw == NULL)
        goto failed;
    hw->bus = hw->inputs = hw->outputs = -1;
    atomic_init(&hw->tone_enabled, false);

    stage = "opening the header GPIO chip";
    chip = find_gpio_chip(NULL, 0);
    if (chip < 0)
        goto failed;
    stage = "opening /dev/i2c-1";
    hw->bus = open_bus();
    if (hw->bus < 0 || probe_devices(hw->bus, NULL, &stage) < 0)
        goto failed;

    stage = "requesting encoder and echo GPIO events";
    hw->encoder = encoder_open(chip);
    if (!hw->encoder)
        goto failed;
    hw->inputs = claim_echo(chip);
    if (hw->inputs < 0)
        goto failed;
    stage = "requesting headlight, buzzer, and trigger GPIO outputs";
    hw->outputs = claim_outputs(chip, led_active_low, buzzer_active_low);
    if (hw->outputs < 0)
        goto failed;
    stage = "initializing LCD1602";
    if (lcd_init(hw) < 0)
        goto failed;
    stage = "initializing MPU6050";
    if (mpu_init(hw->bus) < 0)
        goto failed;

    close(chip);
    return hw;

failed:
    {
        int failure = errno;
        if (error != NULL && error_size > 0)
            snprintf(error, error_size, "%s: %s", stage, strerror(failure));
        if (chip >= 0)
            close(chip);
        vehicle_hw_close(hw);
        errno = failure;
        return NULL;
    }
}

void vehicle_hw_close(VehicleHw *hw)
{
    if (hw == NULL)
        return;
    if (hw->outputs >= 0) {
        vehicle_hw_set_buzzer(hw, false);
        set_outputs(hw, OUTPUT_ALL, false);
        close(hw->outputs);
    }
    encoder_close(hw->encoder);
    if (hw->inputs >= 0)
        close(hw->inputs);
    if (hw->bus >= 0)
        close(hw->bus);
    free(hw);
}

int vehicle_hw_trigger(VehicleHw *hw)
{
    if (hw->trigger_ns != 0)
        return 0;
    uint64_t started = monotonic_ns();
    if (set_outputs(hw, OUTPUT_TRIGGER, true) < 0)
        return -1;
    delay_us(10);
    if (set_outputs(hw, OUTPUT_TRIGGER, false) < 0)
        return -1;
    hw->trigger_ns = started;
    hw->echo_start_ns = 0;
    return 0;
}

static bool read_echo_edge(VehicleHw *hw, const struct gpio_v2_line_event *edge,
                           VehicleHwEvent *event)
{
    if (hw->trigger_ns == 0 || edge->timestamp_ns < hw->trigger_ns ||
        edge->timestamp_ns - hw->trigger_ns > echo_timeout_ns)
        return false;
    if (edge->id == GPIO_V2_LINE_EVENT_RISING_EDGE) {
        hw->echo_start_ns = edge->timestamp_ns;
        return false;
    }
    if (hw->echo_start_ns == 0 || edge->timestamp_ns <= hw->echo_start_ns)
        return false;

    uint64_t width = edge->timestamp_ns - hw->echo_start_ns;
    *event = (VehicleHwEvent){
        .type = VEHICLE_HW_DISTANCE,
        .timestamp_ns = edge->timestamp_ns,
        .centimeters = width * 0.00001715,
    };
    hw->trigger_ns = 0;
    return true;
}

int vehicle_hw_next_event(VehicleHw *hw, VehicleHwEvent *event)
{
    for (unsigned count = 0; count < 128; ++count) {
        struct gpio_v2_line_event edge;
        ssize_t bytes = read(hw->inputs, &edge, sizeof edge);
        if (bytes < 0 && errno == EINTR)
            continue;
        if (bytes < 0 && errno == EAGAIN)
            break;
        if (bytes != (ssize_t)sizeof edge) {
            if (bytes >= 0)
                errno = EIO;
            return -1;
        }

        if (read_echo_edge(hw, &edge, event)) {
            return 1;
        }
    }

    uint64_t now = monotonic_ns();
    if (hw->trigger_ns != 0 && now - hw->trigger_ns >= echo_timeout_ns) {
        *event = (VehicleHwEvent){
            .type = VEHICLE_HW_DISTANCE,
            .timestamp_ns = now,
            .centimeters = -1.0,
        };
        hw->trigger_ns = 0;
        return 1;
    }
    return 0;
}
