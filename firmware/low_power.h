
#ifndef LOW_POWER_H
#define LOW_POWER_H
#include <Adafruit_PWMServoDriver.h>

// Servo idle policy for v0.3: after 30 s with no command and no vision
// target, PWM mode sleep (mode1 SLEEP bit) - servos hold mechanically,
// the chip stops driving. Wake on first command (restart oscillator).
// Save estimate (endurance model v0.2): ~1.4 A -> ~0.05 A at the servo
// rail, stretches the demo reserve by roughly 60-70 min on a full pack.
void pca_sleep(Adafruit_PWMServoDriver &pwm) {
  uint8_t mode1 = 0x10;            // SLEEP bit set, oscillator off
  Wire.beginTransmission(0x40);
  Wire.write(0x00);                // MODE1
  Wire.write(mode1);
  Wire.endTransmission();
}

void pca_wake(Adafruit_PWMServoDriver &pwm) {
  Wire.beginTransmission(0x40);
  Wire.write(0x00);
  Wire.write(0x00);                // MODE1: clear SLEEP, restart
  Wire.endTransmission();
  delayMicroseconds(500);          // oscillator restart per datasheet
}
#endif
