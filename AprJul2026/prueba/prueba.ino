#include <Servo.h>

// Servos (ahora 6)
Servo base;
Servo hombro;
Servo codo;
Servo munecaPitch; // Flexión de muñeca (arriba/abajo)
Servo munecaRoll; // Rotación de muñeca (giro)
Servo pinza;

// Pines (necesitas un pin PWM más, ej: pin 11)
int pinBase = 3;
int pinHombro = 5;
int pinCodo = 6;
int pinMunecaPitch = 9;
int pinMunecaRoll = 10;
int pinPinza = 11; // Cambié a pin 11

// LÍMITES (6 articulaciones)
int baseMin = 0, baseMax = 180;
int hombroMin = -100, hombroMax = 150;
int codoMin = 20, codoMax = 160;
int munecaPitchMin = 0, munecaPitchMax = 180;
int munecaRollMin = 0, munecaRollMax = 180; // Nueva

int pinzaMin = 10, pinzaMax = 90;

// Función limitar (igual)
int limitar(int valor, int minVal, int maxVal) {
if (valor < minVal) return minVal;
if (valor > maxVal) return maxVal;
return valor;
}

void setup() {
base.attach(pinBase);
hombro.attach(pinHombro);
codo.attach(pinCodo);
munecaPitch.attach(pinMunecaPitch);
munecaRoll.attach(pinMunecaRoll);
pinza.attach(pinPinza);
}

void loop() {
// Ángulos de prueba para 6 servos
int angBase = 0;
int angHombro = 30;
int angCodo = 90;
int angMunecaPitch = 90;
int angMunecaRoll = 90;
int angPinza = 50;

// Aplicar límites
angBase = limitar(angBase, baseMin, baseMax);
angHombro = limitar(angHombro, hombroMin, hombroMax);
angCodo = limitar(angCodo, codoMin, codoMax);
angMunecaPitch = limitar(angMunecaPitch, munecaPitchMin, munecaPitchMax);
angMunecaRoll = limitar(angMunecaRoll, munecaRollMin, munecaRollMax);
angPinza = limitar(angPinza, pinzaMin, pinzaMax);

// Movimiento
base.write(angBase);
hombro.write(angHombro);
codo.write(angCodo);
munecaPitch.write(angMunecaPitch);
munecaRoll.write(angMunecaRoll);
pinza.write(angPinza);

delay(2000);
}