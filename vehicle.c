#define _POSIX_C_SOURCE 200809L
#include "vehicle_hw.h"

#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

enum {
    LIGHT_ON = 85, LIGHT_OFF = 110, RAIN_WET = 120, RAIN_DRY = 90,
    TILT_DEG = 25, ROLLOVER_DEG = 55, SHAKE_HOLD_MS = 350,
    ADC_PERIOD_MS = 50, SONAR_PERIOD_MS = 100, MPU_PERIOD_MS = 100,
    LCD_PERIOD_MS = 200, STATUS_PERIOD_MS = 500
};

static const double SHAKE_DELTA_G = 0.15;
static const double SHAKE_MAGNITUDE_G = 0.55;
static const double WHEEL_CIRCUMFERENCE_CM = 20.0;
static const double PULSES_PER_REVOLUTION = 20.0;
static const uint64_t BUTTON_DEBOUNCE_NS = 250000000;

typedef enum { SILENT, OBSTACLE, MOTION, ROLLOVER } Alarm;

typedef struct {
    Alarm alarm;
    uint64_t on_ms;
    uint64_t off_ms;
} Rhythm;

typedef struct {
    int rain_value;
    int light_value;
    bool raining;
    bool headlight;
    double distance_cm;
    double acceleration[3];
    bool has_acceleration;
    double roll;
    double pitch;
    double inclination;
    bool tilted;
    bool rollover;
    uint64_t shake_until_ms;
    uint64_t pulses;
    int64_t position;
    uint64_t last_reset_ns;
    Alarm alarm;
    bool buzzer;
    uint64_t buzzer_phase_ms;
} Vehicle;

static volatile sig_atomic_t stop_requested;

static void stop_on_signal(int signum)
{
    (void)signum;
    stop_requested = 1;
}

static uint64_t milliseconds(void)
{
    struct timespec timestamp;
    clock_gettime(CLOCK_MONOTONIC, &timestamp);
    return (uint64_t)timestamp.tv_sec * 1000 + (uint64_t)timestamp.tv_nsec / 1000000;
}

static Vehicle initial_vehicle(void)
{
    return (Vehicle){.rain_value = -1, .light_value = -1, .distance_cm = -1.0};
}

static void update_analog(Vehicle *vehicle, int rain, int raw_light)
{
    /* AIN0 为雨滴原始值。AIN1 遮挡时电压升高，换算为越亮越大的亮度值。 */
    const int light = 255 - raw_light;
    vehicle->rain_value = rain;
    vehicle->light_value = light;

    /* 双阈值之间维持上一次状态，避免临界点反复跳变。 */
    if (rain >= RAIN_WET) {
        vehicle->raining = true;
    } else if (rain <= RAIN_DRY) {
        vehicle->raining = false;
    }
    if (light <= LIGHT_ON) {
        vehicle->headlight = true;
    } else if (light >= LIGHT_OFF) {
        vehicle->headlight = false;
    }
}

static void update_attitude(Vehicle *vehicle, const double acceleration[3], uint64_t now)
{
    const double degrees_per_radian = 57.29577951308232;
    const double x = acceleration[0], y = acceleration[1], z = acceleration[2];
    const double magnitude = hypot(hypot(x, y), z);
    const double delta = fabs(x - vehicle->acceleration[0]) +
                         fabs(y - vehicle->acceleration[1]) +
                         fabs(z - vehicle->acceleration[2]);

    vehicle->roll = atan2(y, hypot(x, z)) * degrees_per_radian;
    vehicle->pitch = atan2(-x, hypot(y, z)) * degrees_per_radian;
    vehicle->inclination = atan2(hypot(x, y), z) * degrees_per_radian;
    const double max_angle = fmax(fabs(vehicle->roll), fabs(vehicle->pitch));
    vehicle->tilted = max_angle >= TILT_DEG;
    /* Z 轴转向下方时仍判定为侧翻，包括完全倒置。 */
    vehicle->rollover = max_angle >= ROLLOVER_DEG || z < 0.0;
    if (fabs(magnitude - 1.0) > SHAKE_MAGNITUDE_G ||
        (vehicle->has_acceleration && delta > SHAKE_DELTA_G)) {
        vehicle->shake_until_ms = now + SHAKE_HOLD_MS;
    }
    memcpy(vehicle->acceleration, acceleration, sizeof(vehicle->acceleration));
    vehicle->has_acceleration = true;
}

static void update_event(Vehicle *vehicle, const VehicleHwEvent *event)
{
    switch (event->type) {
    case VEHICLE_HW_ENCODER:
        /* 硬件层只上报完整周期，正反转都计入总里程。 */
        vehicle->pulses++;
        vehicle->position += event->direction;
        break;
    case VEHICLE_HW_RESET:
        if (!vehicle->last_reset_ns ||
            event->timestamp_ns - vehicle->last_reset_ns >= BUTTON_DEBOUNCE_NS) {
            vehicle->pulses = 0;
            vehicle->position = 0;
            vehicle->last_reset_ns = event->timestamp_ns;
        }
        break;
    case VEHICLE_HW_DISTANCE:
        vehicle->distance_cm = event->centimeters;
        break;
    }
}

static double mileage(const Vehicle *vehicle)
{
    return vehicle->pulses * WHEEL_CIRCUMFERENCE_CM / (PULSES_PER_REVOLUTION * 100);
}

static Rhythm rhythm_for(const Vehicle *vehicle, uint64_t now)
{
    /* 姿态报警优先于距离报警。侧翻使用更急促的节奏。 */
    if (vehicle->rollover) {
        return (Rhythm){ROLLOVER, 100, 60};
    }
    if (vehicle->tilted || now < vehicle->shake_until_ms) {
        return (Rhythm){MOTION, 80, 120};
    }
    const double distance = vehicle->distance_cm;
    if (!(distance > 0 && distance < 80.0)) {
        return (Rhythm){SILENT, 0, 0};
    }
    const uint64_t off = distance < 10 ? 70 : distance < 20 ? 160 :
                         distance < 40 ? 350 : 700;
    return (Rhythm){OBSTACLE, 70, off};
}

static void update_buzzer(Vehicle *vehicle, Rhythm rhythm, uint64_t now)
{
    if (rhythm.alarm == SILENT) {
        vehicle->buzzer = false;
    } else if (rhythm.alarm != vehicle->alarm) {
        vehicle->buzzer = true;
        vehicle->buzzer_phase_ms = now;
    } else if (now - vehicle->buzzer_phase_ms >=
               (vehicle->buzzer ? rhythm.on_ms : rhythm.off_ms)) {
        vehicle->buzzer = !vehicle->buzzer;
        vehicle->buzzer_phase_ms = now;
    }
    vehicle->alarm = rhythm.alarm;
}

static void lcd_lines(const Vehicle *vehicle, Rhythm rhythm, char first[17], char second[17])
{
    if (mileage(vehicle) < 999.995) {
        snprintf(first, 17, "Mileage:%6.2fm", mileage(vehicle));
    } else {
        snprintf(first, 17, "Km:%12.3f", mileage(vehicle) / 1000);
    }

    if (!vehicle->raining && rhythm.alarm == ROLLOVER) {
        snprintf(second, 17, "Rollover %3.0f", vehicle->inclination);
        return;
    }
    if (!vehicle->raining && rhythm.alarm == MOTION) {
        snprintf(second, 17, "Tilt R%3.0f P%3.0f", vehicle->roll, vehicle->pitch);
        return;
    }
    const char *weather = vehicle->raining ? "Raining" : "Clear";
    const double distance = vehicle->distance_cm;
    if (distance > 0.0 && distance <= 999.0) {
        snprintf(second, 17, "%-7s D:%3.0fcm", weather, distance);
    } else {
        snprintf(second, 17, "%-7s D:---", weather);
    }
}

static void show_status(const Vehicle *vehicle, Rhythm rhythm, const char *tag)
{
    static const char *const alarm_names[] = {"silent", "obstacle", "motion", "rollover"};
    char first[17], second[17];
    lcd_lines(vehicle, rhythm, first, second);
    printf("%s light=%3d AIN1=%3d led=%d rain=%3d wet=%d distance=%6.1fcm pulses=%" PRIu64
           " pos=%" PRId64 " roll=%6.1f pitch=%6.1f alarm=%s buzzer=%d"
           " rhythm=%" PRIu64 "/%" PRIu64 "ms LCD=[%s] [%s]\n",
           tag, vehicle->light_value, 255 - vehicle->light_value, vehicle->headlight, vehicle->rain_value,
           vehicle->raining, vehicle->distance_cm, vehicle->pulses, vehicle->position,
           vehicle->roll, vehicle->pitch, alarm_names[rhythm.alarm], vehicle->buzzer,
           rhythm.on_ms, rhythm.off_ms, first, second);
    fflush(stdout);
}

static bool due(uint64_t now, uint64_t *next, uint64_t period)
{
    /* 各传感器独立按单调时钟调度。 */
    if (now < *next) {
        return false;
    }
    *next = now + period;
    return true;
}

static const char *hardware_loop(VehicleHw *hardware)
{
    Vehicle vehicle = initial_vehicle();
    uint64_t next_analog = 0, next_sonar = 0, next_attitude = 0;
    uint64_t next_lcd = 0, next_status = 0, shown_pulses = UINT64_MAX;
    char shown_first[17] = "", shown_second[17] = "";

    while (!stop_requested) {
        const uint64_t now = milliseconds();
        for (int i = 0; i < 64; i++) {
            VehicleHwEvent event;
            const int result = vehicle_hw_next_event(hardware, &event);
            if (result < 0) {
                return "read GPIO events";
            }
            if (result == 0) {
                break;
            }
            update_event(&vehicle, &event);
        }

        if (vehicle_hw_counts(hardware, &vehicle.position, &vehicle.pulses) < 0)
            return "read encoder";
        if (due(now, &next_analog, ADC_PERIOD_MS)) {
            int rain, raw_light;
            const bool was_on = vehicle.headlight;
            if (vehicle_hw_read_analog(hardware, &rain, &raw_light) < 0) {
                return "read PCF8591";
            }
            update_analog(&vehicle, rain, raw_light);
            if (was_on != vehicle.headlight && vehicle_hw_set_led(hardware, vehicle.headlight) < 0) {
                return "set headlight";
            }
        }
        if (due(now, &next_sonar, SONAR_PERIOD_MS) && vehicle_hw_trigger(hardware) < 0) {
            return "trigger ultrasonic sensor";
        }
        if (due(now, &next_attitude, MPU_PERIOD_MS)) {
            double acceleration[3];
            if (vehicle_hw_read_acceleration(hardware, acceleration) < 0) {
                return "read MPU6050";
            }
            update_attitude(&vehicle, acceleration, now);
        }

        const Rhythm rhythm = rhythm_for(&vehicle, now);
        const bool was_buzzing = vehicle.buzzer;
        update_buzzer(&vehicle, rhythm, now);
        if (was_buzzing != vehicle.buzzer && vehicle_hw_set_buzzer(hardware, vehicle.buzzer) < 0) {
            return "set buzzer";
        }

        if (due(now, &next_lcd, LCD_PERIOD_MS) || shown_pulses != vehicle.pulses) {
            char first[17], second[17];
            lcd_lines(&vehicle, rhythm, first, second);
            if (strcmp(first, shown_first) != 0 || strcmp(second, shown_second) != 0) {
                if (vehicle_hw_show(hardware, first, second) < 0) {
                    return "update LCD1602";
                }
                strcpy(shown_first, first);
                strcpy(shown_second, second);
            }
            shown_pulses = vehicle.pulses;
        }
        if (due(now, &next_status, STATUS_PERIOD_MS)) {
            show_status(&vehicle, rhythm, "hardware");
        }
        const struct timespec pause = {.tv_nsec = 2000000};
        nanosleep(&pause, NULL);
    }
    return NULL;
}

static int run_hardware(bool led_active_low, bool buzzer_active_low)
{
    const struct sigaction handler = {.sa_handler = stop_on_signal};
    sigaction(SIGINT, &handler, NULL);
    sigaction(SIGTERM, &handler, NULL);

    char error[256] = "";
    VehicleHw *hardware = vehicle_hw_open(led_active_low, buzzer_active_low, error, sizeof(error));
    if (!hardware) {
        fprintf(stderr, "Hardware startup failed: %s\n", error[0] ? error : strerror(errno));
        return 1;
    }
    const char *failure = hardware_loop(hardware);
    if (failure && !stop_requested) {
        fprintf(stderr, "Hardware stopped: %s: %s\n", failure, strerror(errno));
    }
    vehicle_hw_close(hardware);
    return failure && !stop_requested ? 1 : 0;
}

static void simulate_event(Vehicle *vehicle, VehicleHwEventType type, uint64_t ns,
                           int direction, double centimeters)
{
    const VehicleHwEvent event = {
        .type = type, .timestamp_ns = ns, .direction = direction, .centimeters = centimeters
    };
    update_event(vehicle, &event);
}

static int run_demo(void)
{
    static const struct {
        const char *name;
        int rain, raw_light;
        double distance;
        double acceleration[3];
    } samples[] = {
        {"bright, dry",        80, 105,  94, {0, 0, 1}},
        {"dark, wet",         145, 185,  67, {0, 0, 1}},
        {"hysteresis, near",  105, 157,  19, {0, 0, 1}},
        {"tilt, still wet",   105, 157,   8, {0, 0.5, 0.8660254}},
        {"severe tilt",        80, 128,   8, {0, 0.8660254, 0.5}},
        {"settling from tilt", 80, 128,  -1, {0, 0, 1}},
        {"level, clear",       80, 128,  -1, {0, 0, 1}},
        {"shake on level",     80, 128,  -1, {0.18, 0, 1}},
        {"level, reset",       80, 128,  -1, {0.18, 0, 1}}
    };
    Vehicle vehicle = initial_vehicle();
    puts("Simulation only. No physical devices are accessed.");
    for (size_t i = 0; i < sizeof(samples) / sizeof(samples[0]); i++) {
        const uint64_t now = 1000 * (i + 1);
        update_analog(&vehicle, samples[i].rain, samples[i].raw_light);
        update_attitude(&vehicle, samples[i].acceleration, now);
        simulate_event(&vehicle, VEHICLE_HW_DISTANCE, now * 1000000, 0, samples[i].distance);
        if (i == 1 || i == 2) {
            for (int j = 0; j < 10; j++) {
                simulate_event(&vehicle, VEHICLE_HW_ENCODER,
                               now * 1000000 + (uint64_t)j * 3000000, i == 1 ? 1 : -1, 0);
            }
        }
        if (i == 8) {
            simulate_event(&vehicle, VEHICLE_HW_RESET, now * 1000000, 0, 0);
        }
        const Rhythm rhythm = rhythm_for(&vehicle, now);
        update_buzzer(&vehicle, rhythm, now);
        show_status(&vehicle, rhythm, samples[i].name);
    }
    return 0;
}

static int self_test(void)
{
    int failures = 0;
#define CHECK(expression) do { if (!(expression)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #expression); failures++; \
} } while (0)

    Vehicle vehicle = initial_vehicle();
    update_analog(&vehicle, 0, 255);
    CHECK(!vehicle.raining && vehicle.headlight && vehicle.light_value == 0);
    update_analog(&vehicle, 255, 0);
    CHECK(vehicle.raining && !vehicle.headlight && vehicle.light_value == 255);
    update_analog(&vehicle, 90, 0);
    CHECK(!vehicle.raining);
    update_analog(&vehicle, 120, 170);
    CHECK(vehicle.raining && vehicle.headlight);
    update_analog(&vehicle, 91, 146);
    CHECK(vehicle.raining && vehicle.headlight);
    update_analog(&vehicle, 90, 145);
    CHECK(!vehicle.raining && !vehicle.headlight);
    update_analog(&vehicle, 119, 169);
    CHECK(!vehicle.raining && !vehicle.headlight);

    const double distances[] = {-1, 0, 9.9, 10, 19.9, 20, 39.9, 40, 79.9, 80};
    const uint64_t off_ms[] = {0, 0, 70, 160, 160, 350, 350, 700, 700, 0};
    for (size_t i = 0; i < sizeof(distances) / sizeof(distances[0]); i++) {
        simulate_event(&vehicle, VEHICLE_HW_DISTANCE, 0, 0, distances[i]);
        const Rhythm rhythm = rhythm_for(&vehicle, 0);
        CHECK(rhythm.off_ms == off_ms[i]);
        CHECK(rhythm.on_ms == (off_ms[i] ? 70 : 0));
    }
    vehicle.distance_cm = 55;
    update_buzzer(&vehicle, rhythm_for(&vehicle, 10), 10);
    CHECK(vehicle.buzzer);
    update_buzzer(&vehicle, rhythm_for(&vehicle, 80), 80);
    CHECK(!vehicle.buzzer);
    vehicle.distance_cm = 5;
    update_buzzer(&vehicle, rhythm_for(&vehicle, 150), 150);
    CHECK(vehicle.buzzer);

    Quadrature q = {.state = 3};
    const unsigned bounce[] = {2, 3, 2, 0, 2, 0, 1, 0, 1, 3};
    for (size_t i = 0; i < sizeof bounce / sizeof *bounce; ++i)
        CHECK(quadrature_advance(&q, bounce[i]) == (i == 9 ? 1 : 0));
    const unsigned reverse[] = {2, 0, 2, 3, 1, 0, 2, 3};
    for (size_t i = 0; i < sizeof reverse / sizeof *reverse; ++i)
        CHECK(quadrature_advance(&q, reverse[i]) == (i == 7 ? -1 : 0));
    CHECK(quadrature_advance(&q, 2) == 0);
    CHECK(quadrature_advance(&q, 1) == 0 && q.partial == 0);
    q = (Quadrature){0};
    for (int i = 0; i < 10000; ++i) {
        CHECK(quadrature_advance(&q, 1) == 0);
        CHECK(quadrature_advance(&q, 3) == 0);
        CHECK(quadrature_advance(&q, 2) == 0);
        CHECK(quadrature_advance(&q, 0) == 1);
    }
    for (int i = 0; i < 20; i++) {
        const uint64_t ns = 1000000 + (uint64_t)i * 10000000;
        simulate_event(&vehicle, VEHICLE_HW_ENCODER, ns, i < 10 ? 1 : -1, 0);
    }
    CHECK(vehicle.pulses == 20 && vehicle.position == 0 && fabs(mileage(&vehicle) - 0.20) < 1e-9);
    simulate_event(&vehicle, VEHICLE_HW_RESET, 300000000, 0, 0);
    CHECK(vehicle.pulses == 0 && vehicle.position == 0);
    simulate_event(&vehicle, VEHICLE_HW_ENCODER, 310000000, -1, 0);
    simulate_event(&vehicle, VEHICLE_HW_RESET, 400000000, 0, 0);
    CHECK(vehicle.pulses == 1 && vehicle.position == -1);

    const double upright[] = {0, 0, 1};
    const double ordinary[] = {0, 0.5, 0.8660254};
    const double severe[] = {0, 0.8660254, 0.5};
    const double inverted[] = {0, 0, -1};
    const double shake[] = {0.18, 0, 1};
    const double magnitude[] = {0, 0, 1.6};
    char first[17], second[17];
    update_attitude(&vehicle, upright, 180);
    CHECK(rhythm_for(&vehicle, 180).alarm == OBSTACLE);
    update_attitude(&vehicle, ordinary, 280);
    CHECK(rhythm_for(&vehicle, 280).alarm == MOTION);
    CHECK(rhythm_for(&vehicle, 280).off_ms == 120);
    update_attitude(&vehicle, severe, 380);
    CHECK(rhythm_for(&vehicle, 380).alarm == ROLLOVER);
    CHECK(rhythm_for(&vehicle, 380).off_ms == 60);
    update_attitude(&vehicle, inverted, 480);
    CHECK(rhythm_for(&vehicle, 480).alarm == ROLLOVER);
    lcd_lines(&vehicle, rhythm_for(&vehicle, 480), first, second);
    CHECK(strcmp(second, "Rollover 180") == 0);
    update_attitude(&vehicle, upright, 580);
    update_attitude(&vehicle, shake, 1000);
    CHECK(rhythm_for(&vehicle, 1000).alarm == MOTION);
    CHECK(rhythm_for(&vehicle, 1350).alarm == OBSTACLE);
    vehicle = initial_vehicle();
    update_attitude(&vehicle, magnitude, 1500);
    CHECK(rhythm_for(&vehicle, 1500).alarm == MOTION);

    vehicle.distance_cm = 19;
    lcd_lines(&vehicle, rhythm_for(&vehicle, 1500), first, second);
    CHECK(strncmp(second, "Tilt", 4) == 0);
    update_analog(&vehicle, 145, 150);
    lcd_lines(&vehicle, rhythm_for(&vehicle, 1500), first, second);
    CHECK(strcmp(first, "Mileage:  0.00m") == 0);
    CHECK(strcmp(second, "Raining D: 19cm") == 0);

#undef CHECK
    if (failures == 0) {
        puts("PASS: all five functions, display, thresholds, debounce and alarm priority.");
    }
    return failures ? 1 : 0;
}

static void usage(FILE *out, const char *program)
{
    fprintf(out, "Usage: %s --check | --demo | --self-test | --hardware"
                 " [--led-active-high] [--buzzer-active-high]\n", program);
}

int main(int argc, char *argv[])
{
    if (argc == 1 || (argc == 2 && strcmp(argv[1], "--help") == 0)) {
        usage(stdout, argv[0]);
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "--check") == 0) {
        return vehicle_hw_check(stdout) == 0 ? 0 : 1;
    }
    if (argc == 2 && strcmp(argv[1], "--demo") == 0) {
        return run_demo();
    }
    if (argc == 2 && strcmp(argv[1], "--self-test") == 0) {
        return self_test();
    }
    if (strcmp(argv[1], "--hardware") == 0) {
        bool led_active_low = true, buzzer_active_low = true;
        for (int i = 2; i < argc; i++) {
            if (strcmp(argv[i], "--led-active-high") == 0) {
                led_active_low = false;
            } else if (strcmp(argv[i], "--buzzer-active-high") == 0) {
                buzzer_active_low = false;
            } else {
                usage(stderr, argv[0]);
                return 2;
            }
        }
        return run_hardware(led_active_low, buzzer_active_low);
    }
    usage(stderr, argv[0]);
    return 2;
}
