#ifndef VEHICLE_HW_H
#define VEHICLE_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

typedef struct VehicleHw VehicleHw;

typedef struct {
    unsigned state;
    int partial;
} Quadrature;

/* Bit 0 = CLK, bit 1 = DT. Only a full cycle emits a signed pulse. */
int quadrature_advance(Quadrature *decoder, unsigned state);
typedef struct Encoder Encoder;
Encoder *encoder_open(int chip);
int encoder_read(Encoder *e, int64_t *position, uint64_t *total, uint64_t *stats);
void encoder_close(Encoder *e);
int vehicle_hw_counts(VehicleHw *hw, int64_t *position, uint64_t *total);

typedef enum {
    VEHICLE_HW_ENCODER,
    VEHICLE_HW_RESET,
    VEHICLE_HW_DISTANCE
} VehicleHwEventType;

typedef struct {
    VehicleHwEventType type;
    uint64_t timestamp_ns;
    int direction;
    double centimeters;
} VehicleHwEvent;

/* Check requires no GPIO line claims. Diagnostics go to out. */
int vehicle_hw_check(FILE *out);
VehicleHw *vehicle_hw_open(bool led_active_low, bool buzzer_active_low,
                           char *error, size_t error_size);
void vehicle_hw_close(VehicleHw *hw);
int vehicle_hw_read_analog(VehicleHw *hw, int *rain, int *light);
int vehicle_hw_read_acceleration(VehicleHw *hw, double acceleration[3]);
int vehicle_hw_set_led(VehicleHw *hw, bool on);
int vehicle_hw_set_buzzer(VehicleHw *hw, bool on);
int vehicle_hw_show(VehicleHw *hw, const char *first, const char *second);

/* The echo is collected by next_event. A negative distance means no echo. */
int vehicle_hw_trigger(VehicleHw *hw);
/* Returns 1 for an event, 0 if none is ready, or -1 on failure. */
int vehicle_hw_next_event(VehicleHw *hw, VehicleHwEvent *event);

#endif
