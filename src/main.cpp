#include <Arduino.h>
#include "UltrasonicDriver.h"

// JSN-SR04T-3.0 Mode 0 (Trigger/Echo)
// TRIG → GPIO33, ECHO → GPIO25

ultrasonic_t sonar;

hw_timer_t *timer0 = NULL;
volatile bool measureNow = false;

void IRAM_ATTR onTimer0() {
  measureNow = true;
}

void setup() {
  Serial.begin(115200);

  ultrasonic_begin(&sonar, 33, 25);
  ultrasonic_set_temperature(&sonar, 22.0f);

  // Hardware Timer 0: 100ms = 10 FPS
  timer0 = timerBegin(0, 80, true);
  timerAttachInterrupt(timer0, &onTimer0, true);
  timerAlarmWrite(timer0, 100000, true);
  timerAlarmEnable(timer0);

  Serial.println("JSN-SR04T-3.0 Ready — 10 FPS");
}

void loop() {
  if (measureNow) {
    measureNow = false;
    ultrasonic_start(&sonar);
  }

  ultrasonic_update(&sonar);

  if (ultrasonic_is_ready(&sonar)) {
    if (ultrasonic_is_timeout(&sonar)) {
      Serial.println("Out of range");
    } else {
      Serial.print("Distance: ");
      Serial.print(ultrasonic_get_distance_cm(&sonar), 1);
      Serial.println(" cm");
    }
  }
}
