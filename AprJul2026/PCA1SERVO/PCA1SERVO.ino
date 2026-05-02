#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver();

// Valores típicos para servo (pueden variar)
#define SERVOMIN  150  // pulso mínimo
#define SERVOMAX  600  // pulso máximo

void setup() {
  Serial.begin(9600);
  
  pca.begin();
  pca.setPWMFreq(50); // Frecuencia para servos (50 Hz)
}

void loop() {
  // Mover a 0 grados
  setServoAngle(0, 0);
  delay(2000);

  // Mover a 90 grados
  setServoAngle(0, 135);
  delay(2000);

  // Mover a 180 grados
  setServoAngle(0, 270);
  delay(2000);
}

// Función para convertir ángulo a pulso
void setServoAngle(uint8_t canal, int angulo) {
  int pulso = map(angulo, 0, 270, SERVOMIN, SERVOMAX);
  pca.setPWM(canal, 0, pulso);
}