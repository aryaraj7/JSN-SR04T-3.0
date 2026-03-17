#ifndef ULTRASONIC_DRIVER_H
#define ULTRASONIC_DRIVER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    US_IDLE,
    US_TRIGGER,
    US_WAIT_ECHO,
    US_DONE
} ultrasonic_state_t;

#define US_TRIGGER_DURATION_US  20       /* JSN-SR04T-3.0 needs >=20us trigger */
#define US_ECHO_TIMEOUT_MS      25       /* ~400cm = 23.3ms + margin */
#define US_MAX_RANGE_CM         400.0f
#define US_MIN_RANGE_CM         21.0f    /* JSN-SR04T-3.0 min range */
#define US_MEDIAN_WINDOW        9        /* 9 samples for strong outlier rejection */
#define US_JUMP_THRESHOLD_CM    50.0f    /* spike detection threshold */
#define US_JUMP_CONFIRM         3        /* consecutive readings to confirm a real jump */
#define US_MIN_ECHO_US          1220     /* ~21cm */
#define US_MAX_ECHO_US          23500    /* ~400cm */

typedef struct {
    uint8_t trigger_pin;
    uint8_t echo_pin;
    ultrasonic_state_t state;
    unsigned long trigger_start_us;
    unsigned long wait_start_ms;
    float temperature_c;
    float last_distance_cm;
    float filter_buf[US_MEDIAN_WINDOW];
    uint8_t filter_count;
    uint8_t filter_index;
    bool timed_out;

    /* Harmonic echo rejection */
    float accepted_cm;
    float pending_cm;
    uint8_t jump_confirm_count;
    bool has_accepted;
} ultrasonic_t;

void ultrasonic_begin(ultrasonic_t *dev, uint8_t trigger_pin, uint8_t echo_pin);
void ultrasonic_set_temperature(ultrasonic_t *dev, float celsius);
void ultrasonic_start(ultrasonic_t *dev);
void ultrasonic_update(ultrasonic_t *dev);
bool ultrasonic_is_ready(ultrasonic_t *dev);
float ultrasonic_get_distance_cm(const ultrasonic_t *dev);
bool ultrasonic_is_timeout(const ultrasonic_t *dev);

#ifdef __cplusplus
}
#endif

#endif
