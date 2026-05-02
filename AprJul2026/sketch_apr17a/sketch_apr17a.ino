#include <Servo.h>
enum Posicion {
  REPOSO,
  LISTO
};
Servo base; // Servo que gira toda la base (izquierda/derecha)
// HOMBRO: usa 2 servos para tener más fuerza
Servo hombroIzquierdo;
Servo hombroDerecho;
// CODO: también usa 2 servos para más fuerza
Servo codoIzquierdo;
Servo codoDerecho;
// MUÑECAS: cada una usa 1 servo
Servo munecaPitch;
Servo munecaRoll;
Servo pinza;

const int pinBase = 3; // Servo base → pin digital 3
const int pinHombroIzq = 5; // Servo hombro izquierdo → pin 5
const int pinHombroDer = 4; // Servo hombro derecho → pin 4
const int pinCodoIzq = 6; // Servo codo izquierdo → pin 6
const int pinCodoDer = 7; // Servo codo derecho → pin 7
const int pinMunecaPitch = 9; // Servo muñeca pitch → pin 9
const int pinMunecaRoll = 10; // Servo muñeca roll → pin 10
const int pinPinza = 11; // Servo pinza → pin 11
//Limites de seguridad (Ajustables)
int baseMin = 0; // Mínimo que puede girar la base (0° = todo a la izquierda)
int baseMax = 180; // Máximo que puede girar la base (180° = todo a la derecha)
int hombroMin = 30; // Mínimo que baja el hombro (30° = brazo abajo)
int hombroMax = 150; // Máximo que sube el hombro (150° = brazo arriba)
int codoMin = 20; // Mínimo que se dobla el codo (20° = brazo plegado)
int codoMax = 160; // Máximo que se estira el codo (160° = brazo recto)
int munecaPitchMin = 0; // Mínimo (0° = mano apuntando abajo)

int munecaPitchMax = 180; // Máximo (180° = mano apuntando arriba)
int munecaRollMin = 0; // Mínimo rotación (0° = posición neutral)
int munecaRollMax = 180; // Máximo rotación (180° = media vuelta)
//(En realidad es el servomotor de la camara)
int pinzaMin = 10; // Mínimo
int pinzaMax = 90; // Máximo

// Configuracion de movimiento
int pasoMovimiento = 5; // Cuántos grados se mueve en cada paso (5° = suave)
int delayPaso = 15; // Espera 15 milisegundos entre paso y paso (más lento = más suave)

//Funcion de limitacion para los servomotores
int limitar(int valor, int minVal, int maxVal) {
if (valor < minVal) { // Si el valor es MENOR que el mínimo...
return minVal; // ...usa el mínimo permitido
}
if (valor > maxVal) { // Si el valor es MAYOR que el máximo...
return maxVal; // ...usa el máximo permitido
}
return valor; // Si está dentro del rango, úsalo tal cual
}
//Inversion de angulos para los servomotores gemelos.
int invertirAngulo(int angulo, int minVal, int maxVal) {
return minVal + (maxVal - angulo);
}
//Movimiento individual suave
void moverServo(Servo& servo, int destino, int paso = 5, int delayMs = 15) {
// Obtener la posición actual del servo
int actual = servo.read();
// Si ya está en la posición deseada, no hacer nada
if (actual == destino) return;
int direccion = (destino > actual) ? paso : -paso;


for (int ang = actual; abs(ang - destino) > paso; ang += direccion) {
servo.write(ang);
delay(delayMs); // Esperar un momento (para que sea suave)
}
servo.write(destino);
}
//Mover los servos del hombro de manera sincronizada.
void moverHombro(int destino, int paso = 5, int delayMs = 15) {
destino = limitar(destino, hombroMin, hombroMax);
// Obtener posición actual del servo izquierdo
int actual = hombroIzquierdo.read();
// Si ya está en la posición deseada, no hacer nada
if (actual == destino) return;
// Calcular dirección
int direccion = (destino > actual) ? paso : -paso;
// Calcular el ángulo final para el servo derecho (invertido)
int destinoDer = invertirAngulo(destino, hombroMin, hombroMax);
// Bucle: mover ambos servos paso a paso
for (int ang = actual; abs(ang - destino) > paso; ang += direccion) {
// Mover izquierdo al ángulo actual
hombroIzquierdo.write(ang);
// Mover derecho al ángulo INVERTIDO del actual
hombroDerecho.write(invertirAngulo(ang, hombroMin, hombroMax));
delay(delayMs);
}
hombroIzquierdo.write(destino);
hombroDerecho.write(destinoDer);
}
//Mover servos del codo de manera sincronizada
void moverCodo(int destino, int paso = 5, int delayMs = 15) {
destino = limitar(destino, codoMin, codoMax);
int actual = codoIzquierdo.read();

if (actual == destino) return;
int direccion = (destino > actual) ? paso : -paso;
int destinoDer = invertirAngulo(destino, codoMin, codoMax);
for (int ang = actual; abs(ang - destino) > paso; ang += direccion) {
codoIzquierdo.write(ang);
codoDerecho.write(invertirAngulo(ang, codoMin, codoMax));
delay(delayMs);
}
codoIzquierdo.write(destino);
codoDerecho.write(destinoDer);
}
//Funciones extras para el movimiento del brazo.
void moverMunecaPitch(int destino, int paso = 5, int delayMs = 15) {
destino = limitar(destino, munecaPitchMin, munecaPitchMax);
moverServo(munecaPitch, destino, paso, delayMs);
}
void moverMunecaRoll(int destino, int paso = 5, int delayMs = 15) {
destino = limitar(destino, munecaRollMin, munecaRollMax);
moverServo(munecaRoll, destino, paso, delayMs);
}
void moverPinza(int destino, int paso = 5, int delayMs = 15) {
destino = limitar(destino, pinzaMin, pinzaMax);
moverServo(pinza, destino, paso, delayMs);
}
void moverBase(int angulo, int paso = 10, int delayMs = 15) {
angulo = limitar(angulo, baseMin, baseMax);
moverServo(base, angulo, paso, delayMs);
}
void irAPosicion(Posicion pos) {
switch(pos) {
case REPOSO: // Posición: BRAZO PLEGADO Y HACIA ABAJO
moverHombro(60);
moverCodo(140);
moverMunecaPitch(90);
moverMunecaRoll(90);
break;

case LISTO: // Posición: NEUTRA PARA TRABAJAR
moverHombro(90);
moverCodo(90);
moverMunecaPitch(90);
moverMunecaRoll(90);
break;

}
}
void setup() {
Serial.begin(9600);
Serial.println();
Serial.println();
Serial.println();

base.attach(pinBase);
hombroIzquierdo.attach(pinHombroIzq);
hombroDerecho.attach(pinHombroDer);
codoIzquierdo.attach(pinCodoIzq);
codoDerecho.attach(pinCodoDer);
munecaPitch.attach(pinMunecaPitch);
munecaRoll.attach(pinMunecaRoll);
pinza.attach(pinPinza);
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();

Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();
Serial.println();

Serial.println();
irAPosicion(REPOSO);
delay(1000);
moverBase(90); // Centrar la base
Serial.println();
Serial.println();
Serial.println();
}
//Variables control manual
int angBase = 90;
int angHombro = 90;
int angCodo = 90;
int angMunecaPitch = 90;
int angMunecaRoll = 90;
int angPinza = 50;

void loop() {
if (Serial.available() > 0) {
char comando = Serial.read();
switch(comando) {

case 'r':
Serial.println();
irAPosicion(REPOSO);
break;

case 'l':
Serial.println();
irAPosicion(LISTO);
break;
//Control manual
case 'q':
angBase = max(angBase - 10, baseMin);
moverBase(angBase);
Serial.println();
Serial.println(angBase);
break;
case 'a':
angBase = min(angBase + 10, baseMax);
moverBase(angBase);
Serial.println();
Serial.println(angBase);
break;
case 'w':
angHombro = max(angHombro - 10, hombroMin);
moverHombro(angHombro);
Serial.println();
Serial.println(angHombro);
break;
case 's':
angHombro = min(angHombro + 10, hombroMax);
moverHombro(angHombro);
Serial.println();
Serial.println(angHombro);
break;

case 'e':
angCodo = max(angCodo - 10, codoMin);
moverCodo(angCodo);
Serial.println();
Serial.println(angCodo);
break;
case 'd':
angCodo = min(angCodo + 10, codoMax);
moverCodo(angCodo);
Serial.println();
Serial.println(angCodo);
break;
case 'k':
angMunecaPitch = max(angMunecaPitch - 10, munecaPitchMin);
moverMunecaPitch(angMunecaPitch);
Serial.println();
Serial.println(angMunecaPitch);
break;
case 'f':
angMunecaPitch = min(angMunecaPitch + 10, munecaPitchMax);
moverMunecaPitch(angMunecaPitch);
Serial.println();
Serial.println(angMunecaPitch);
break;
case 't':
angMunecaRoll = max(angMunecaRoll - 10, munecaRollMin);
moverMunecaRoll(angMunecaRoll);
Serial.println();
Serial.println(angMunecaRoll);
break;
case 'g':
angMunecaRoll = min(angMunecaRoll + 10, munecaRollMax);
moverMunecaRoll(angMunecaRoll);
Serial.println();
Serial.println(angMunecaRoll);
break;

case 'y':
angPinza = max(angPinza - 10, pinzaMin);

moverPinza(angPinza);
Serial.println();
if(angPinza == pinzaMin) Serial.println("CERRADA");
else if(angPinza == pinzaMax) Serial.println("ABIERTA");
else Serial.println(angPinza);
break;
case 'h':
angPinza = min(angPinza + 10, pinzaMax);
moverPinza(angPinza);
Serial.println();
if(angPinza == pinzaMin) Serial.println("CERRADA");
else if(angPinza == pinzaMax) Serial.println("ABIERTA");
else Serial.println(angPinza);
break;
// Si no reconoce el comando, ignorar
default:
// No hacer nada con comandos desconocidos
break;
}
}
}