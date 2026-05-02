#include <Servo.h>

char accion;
// Servos (ahora 6)
Servo hombroi;
Servo hombrod;
Servo codoi;
Servo codod;
Servo muneca; // Flexión de muñeca (arriba/abajo)
Servo roll; // Rotación de muñeca (giro)

// Pines (necesitas un pin PWM más, ej: pin 11)
int pinhombroi = 4;
int pinhombrod = 5;
int pincodoi = 6;
int pincodod = 7;
int pinmuneca = 9;
int pinroll = 10;

// LÍMITES (6 articulaciones)
int hombroiMin = 30, hombroiMax = 150;
int hombrodMin = 30, hombrodMax = 150;
int codoiMin = 20, codoiMax = 160;
int cododMin = 20, cododMax = 160;
int munecaMin = 0, munecaMax = 180;
int rollMin = 0, rollMax = 180; // Nueva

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
}
void moverhombro() {
  Serial.println("Ingresa angulo para el hombro:");

  // Esperar hasta que llegue un numero (no solo cualquier caracter)
  while (true) {
    if (Serial.available() > 0) {
      if (isDigit(Serial.peek())) {
        break; // ya viene un número
      } else {
        Serial.read(); // descartar basura (\n, espacios, etc.)
      }
    }
  }

  int anghombroi = Serial.parseInt();
  anghombroi = limitar(anghombroi, hombroiMin, hombroiMax);
  // limpiar buffer después de leer
  while (Serial.available() > 0) {
    Serial.read();
  }

  int anghombrod = 180 - anghombroi;

  Serial.print("Valor recibido: ");
  Serial.println(anghombroi);
  Serial.println(anghombrod);
  delay(2000);
  hombroi.write(anghombroi);
  hombrod.write(anghombrod);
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

    default:
      Serial.println("Comando no valido");
      break;
  }

  Serial.println("\nEscribe otro comando:");
}