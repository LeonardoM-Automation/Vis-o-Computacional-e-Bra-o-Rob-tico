#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const int CANAL = 1;
const int SERVO_MIN = 150;   // ~0°
const int SERVO_MAX = 300;   // ~180°

void setup()
{
  Serial.begin(115200);
  Wire.begin(21, 22);
  pwm.begin();
  pwm.setPWMFreq(50);        // 50 Hz para servos
  delay(10);

  // Começa no meio, devagar, pra não dar tranco
  pwm.setPWM(CANAL, 0, (SERVO_MIN + SERVO_MAX) / 2);
  delay(1000);
}

void loop()
{
  pwm.setPWM(0, 0, 45);
  /*
  for (int pos = SERVO_MIN; pos <= SERVO_MAX; pos += 5)
  {
    pwm.setPWM(CANAL, 0, pos);
    Serial.println(pos);
    delay(20);
  }
  delay(500);

  for (int pos = SERVO_MAX; pos >= SERVO_MIN; pos -= 5)
  {
    pwm.setPWM(CANAL, 0, pos);
    Serial.println(pos);
    delay(20);
  }
  delay(500);
  */
}