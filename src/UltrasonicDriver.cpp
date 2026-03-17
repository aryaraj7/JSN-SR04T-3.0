#include "UltrasonicDriver.h"
#include <Arduino.h>
#include <math.h>

/*
 * JSN-SR04T-3.0 Mode 0 (Trigger/Echo) Driver
 * Uses Hardware Timer 1 for precise echo pulse measurement
 * 9-sample median filter + harmonic echo rejection
 */

static hw_timer_t *echo_timer = NULL;
static volatile uint8_t  s_echo_pin = 0;
static volatile uint32_t echo_start_ticks = 0;
static volatile uint32_t echo_duration_us = 0;
static volatile bool     echo_received = false;
static volatile bool     echo_in_progress = false;

static void sort_floats(float *arr, uint8_t n) {
    for (uint8_t i = 1; i < n; i++) {
        float key = arr[i];
        int8_t j = i - 1;
        while (j >= 0 && arr[j] > key) {
            arr[j + 1] = arr[j];
            j--;
        }
        arr[j + 1] = key;
    }
}

static void IRAM_ATTR echo_isr(void) {
    if (digitalRead(s_echo_pin)) {
        echo_start_ticks = (uint32_t)timerRead(echo_timer);
        echo_in_progress = true;
    } else {
        if (echo_in_progress) {
            uint32_t now = (uint32_t)timerRead(echo_timer);
            uint32_t duration = now - echo_start_ticks;

            /* Hardware-level rejection */
            if (duration >= US_MIN_ECHO_US && duration <= US_MAX_ECHO_US) {
                echo_duration_us = duration;
                echo_received = true;
            }
            echo_in_progress = false;
        }
    }
}

void ultrasonic_begin(ultrasonic_t *dev, uint8_t trigger_pin, uint8_t echo_pin) {
    dev->trigger_pin        = trigger_pin;
    dev->echo_pin           = echo_pin;
    dev->state              = US_IDLE;
    dev->temperature_c      = 20.0f;
    dev->last_distance_cm   = -1.0f;
    dev->timed_out          = false;
    dev->filter_count       = 0;
    dev->filter_index       = 0;
    dev->accepted_cm        = 0.0f;
    dev->pending_cm         = 0.0f;
    dev->jump_confirm_count = 0;
    dev->has_accepted       = false;

    for (uint8_t i = 0; i < US_MEDIAN_WINDOW; i++)
        dev->filter_buf[i] = 0.0f;

    s_echo_pin = echo_pin;

    pinMode(trigger_pin, OUTPUT);
    digitalWrite(trigger_pin, LOW);
    pinMode(echo_pin, INPUT);

    /* Hardware Timer 1: 1us per tick free-running counter */
    echo_timer = timerBegin(1, 80, true);
    timerStart(echo_timer);

    attachInterrupt(digitalPinToInterrupt(echo_pin), echo_isr, CHANGE);
}

void ultrasonic_set_temperature(ultrasonic_t *dev, float celsius) {
    dev->temperature_c = celsius;
}

void ultrasonic_start(ultrasonic_t *dev) {
    if (dev->state != US_IDLE) return;

    echo_received = false;
    echo_in_progress = false;
    dev->timed_out = false;

    digitalWrite(dev->trigger_pin, HIGH);
    dev->trigger_start_us = micros();
    dev->state = US_TRIGGER;
}

void ultrasonic_update(ultrasonic_t *dev) {
    switch (dev->state) {

        case US_IDLE:
            break;

        case US_TRIGGER:
            if (micros() - dev->trigger_start_us >= US_TRIGGER_DURATION_US) {
                digitalWrite(dev->trigger_pin, LOW);
                echo_received = false;
                echo_in_progress = false;
                dev->wait_start_ms = millis();
                dev->state = US_WAIT_ECHO;
            }
            break;

        case US_WAIT_ECHO:
            if (echo_received) {
                float speed = 331.3f + 0.606f * dev->temperature_c;
                float dist = (echo_duration_us * speed) / 20000.0f;

                if (dist < US_MIN_RANGE_CM || dist > US_MAX_RANGE_CM) {
                    dev->last_distance_cm = -1.0f;
                    dev->timed_out = true;
                    dev->state = US_DONE;
                    break;
                }

                /* Median filter */
                dev->filter_buf[dev->filter_index] = dist;
                dev->filter_index = (dev->filter_index + 1) % US_MEDIAN_WINDOW;
                if (dev->filter_count < US_MEDIAN_WINDOW)
                    dev->filter_count++;

                float sorted[US_MEDIAN_WINDOW];
                for (uint8_t i = 0; i < dev->filter_count; i++)
                    sorted[i] = dev->filter_buf[i];
                sort_floats(sorted, dev->filter_count);
                float median = sorted[dev->filter_count / 2];

                /* Harmonic echo rejection */
                if (!dev->has_accepted) {
                    dev->accepted_cm = median;
                    dev->last_distance_cm = median;
                    dev->has_accepted = true;
                    dev->timed_out = false;
                } else {
                    float diff = fabsf(median - dev->accepted_cm);

                    if (diff <= US_JUMP_THRESHOLD_CM) {
                        dev->accepted_cm = median;
                        dev->last_distance_cm = median;
                        dev->jump_confirm_count = 0;
                        dev->timed_out = false;
                    } else {
                        if (fabsf(median - dev->pending_cm) <= US_JUMP_THRESHOLD_CM) {
                            dev->jump_confirm_count++;
                        } else {
                            dev->pending_cm = median;
                            dev->jump_confirm_count = 1;
                        }

                        if (dev->jump_confirm_count >= US_JUMP_CONFIRM) {
                            dev->accepted_cm = median;
                            dev->last_distance_cm = median;
                            dev->jump_confirm_count = 0;
                            dev->timed_out = false;
                        } else {
                            dev->last_distance_cm = dev->accepted_cm;
                            dev->timed_out = false;
                        }
                    }
                }

                dev->state = US_DONE;

            } else if (millis() - dev->wait_start_ms >= US_ECHO_TIMEOUT_MS) {
                dev->last_distance_cm = -1.0f;
                dev->timed_out = true;
                dev->state = US_DONE;
            }
            break;

        case US_DONE:
            break;
    }
}

bool ultrasonic_is_ready(ultrasonic_t *dev) {
    if (dev->state == US_DONE) {
        dev->state = US_IDLE;
        return true;
    }
    return false;
}

float ultrasonic_get_distance_cm(const ultrasonic_t *dev) {
    return dev->last_distance_cm;
}

bool ultrasonic_is_timeout(const ultrasonic_t *dev) {
    return dev->timed_out;
}
