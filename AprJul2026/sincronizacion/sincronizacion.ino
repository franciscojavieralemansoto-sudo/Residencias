#include <Servo.h>

char accion;
// Servos (ahora 6)
Servo hombroi;
Servo hombrod;
Servo codoi;
Servo codod;
Servo muneca; // Flexión de muñeca (arriba/abajo)
Servo roll; // Rotación de muñeca (giro)
Servo mano;

// Pines (necesitas un pin PWM más, ej: pin 11)
int pinhombroi = 4;
int pinhombrod = 5;
int pincodoi = 6;
int pincodod = 7;
int pinmuneca = 8;
int pinroll = 9;
int pinmano = 10;

// LÍMITES (6 articulaciones)
int hombroiMin = 0, hombroiMax = 180;
int hombrodMin = 0, hombrodMax = 180;
int codoiMin = 0, codoiMax = 180;
int cododMin = 0, cododMax = 180;
int munecaMin = 0, munecaMax = 180;
int rollMin = 0, rollMax = 180; // Nueva
int manoMin = 0, manoMax = 180; // Nueva

// Función limitar (igual)
int limitar(int valor, int minVal, int maxVal) {
if (valor < minVal) return minVal;
if (valor > maxVal) return maxVal;
return valor;
}

void setup() {
  Serial.begin(9600);
  hombroi.attach(pinhombroi);
  hombrod.attach(pinhombrod);
  codoi.attach(pincodoi);
  codod.attach(pincodod);
  muneca.attach(pinmuneca);
  roll.attach(pinroll);
  mano.attach(pinmano);
}
void moverhombro() {
  Serial.println("Ingresa angulo para el hombro:");

  // Esperar hasta que llegue un número válido
  while (true) {
    if (Serial.available() > 0) {
      char c = Serial.peek();

      if (isDigit(c) || c == '-') {
        break; // ya viene un número
      } else {
        Serial.read(); // descartar basura (\n, espacios, etc.)
      }
    }
  }

  int destino = Serial.parseInt();

  // Limpiar buffer después de leer
  while (Serial.available() > 0) {
    Serial.read();
  }

  destino = limitar(destino, hombroiMin, hombroiMax);

  int actual = hombroi.read(); // posición actual

  while (actual != destino) {
    if (actual < destino) actual++;
    else actual--;

    int opuesto = 180 - actual;

    hombroi.write(actual);
    hombrod.write(opuesto);

    delay(50); // ajusta velocidad
  }

  Serial.print("Posicion final: ");
  Serial.println(destino);
}
void movercodo() {
  Serial.println("Ingresa angulo para el codo:");

  // Esperar hasta que llegue un número válido
  while (true) {
    if (Serial.available() > 0) {
      char c = Serial.peek();

      if (isDigit(c) || c == '-') {
        break; // ya viene un número
      } else {
        Serial.read(); // descartar basura (\n, espacios, etc.)
      }
    }
  }

  int destinoc = Serial.parseInt();

  // Limpiar buffer después de leer
  while (Serial.available() > 0) {
    Serial.read();
  }

  destinoc = limitar(destinoc, codoiMin, codoiMax);

  int actualc = codoi.read(); // posición actual

  while (actualc != destinoc) {
    if (actualc < destinoc) actualc++;
    else actualc--;

    int opuestoc = 180 - actualc;

    codoi.write(actualc);
    codod.write(opuestoc);

    delay(10); // ajusta velocidad
  }

  Serial.print("Posicion final: ");
  Serial.println(destinoc);
}
void movermuneca() {
  Serial.println("Ingresa angulo para la muneca:");

  // Esperar hasta que llegue un número válido
  while (true) {
    if (Serial.available() > 0) {
      char c = Serial.peek();

      if (isDigit(c) || c == '-') {
        break; // ya viene un número
      } else {
        Serial.read(); // descartar basura (\n, espacios, etc.)
      }
    }
  }

  int destinom = Serial.parseInt();

  // Limpiar buffer después de leer
  while (Serial.available() > 0) {
    Serial.read();
  }

  destinom = limitar(destinom, munecaMin, munecaMax);

  int actualm = muneca.read(); // posición actual

  while (actualm != destinom) {
    if (actualm < destinom) actualm++;
    else actualm--;

    muneca.write(actualm);

    delay(10); // ajusta velocidad
  }

  Serial.print("Posicion final: ");
  Serial.println(destinom);
}
void loop() {
  Serial.println("Esperando comando...");

  // ESPERAR hasta que llegue algo por Serial
  while (Serial.available() == 0) {
    // aquí no hace nada, solo espera
  }

  char comando = Serial.read();

  // Ignorar saltos de línea
  if (comando == '\n' || comando == '\r') return;

  Serial.print("Comando recibido: ");
  Serial.println(comando);

  switch (comando) {
    case 'h':
      moverhombro();
      break;
    case 'c':
      movercodo();
      break;
    case 'm':
      movermuneca();
      break;

    default:
      Serial.println("Comando no valido");
      break;
  }

  Serial.println("\nEscribe otro comando:");
}