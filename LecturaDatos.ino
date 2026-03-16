#include "DHT.h"

#define DHTPIN 21
#define DHTTYPE DHT22

// Pines HC-SR04 (ajusta si hace falta)
#define TRIG_PIN 22
#define ECHO_PIN 23

DHT dht(DHTPIN, DHTTYPE);

int tem = 0;
int hum = 0;
long distancia_cm = -1;

void setup() {
  Serial.begin(9600);
  dht.begin();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  delay(50);
}

void loop() {
  lectura_sensores();
  lectura_hcsr04();
  imprimir_serial();
  enviar_datos2(); // ahora envía temp, hum, distancia(1 byte)
  delay(10000);
}

void lectura_sensores() {
  float tf = dht.readTemperature();
  float hf = dht.readHumidity();

  if (isnan(tf)) {
    tem = -1; // marcar inválido
  } else {
    tem = (int) round(tf);
    if (tem < 0) tem = 0; // si quieres negativos cambia el protocolo
    if (tem > 254) tem = 254;
  }

  if (isnan(hf)) {
    hum = -1;
  } else {
    hum = (int) round(hf);
    if (hum < 0) hum = 0;
    if (hum > 254) hum = 254;
  }
}

// Medida HC-SR04 con micros() (timeout incluido)
void lectura_hcsr04() {
  const unsigned long timeout = 30000UL; // 30 ms timeout (aprox 5 m)
  unsigned long startTime;

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // esperar subida ECHO
  startTime = micros();
  while (digitalRead(ECHO_PIN) == LOW) {
    if (micros() - startTime > timeout) { distancia_cm = -1; return; }
  }

  // medir ancho
  unsigned long t0 = micros();
  while (digitalRead(ECHO_PIN) == HIGH) {
    if (micros() - t0 > timeout) { distancia_cm = -1; return; }
  }
  unsigned long duracion = micros() - t0;

  // convertir a cm (aprox duracion/58)
  distancia_cm = (long)(duracion / 58.0);
  // Si quieres limitar el rango:
  if (distancia_cm < 0) distancia_cm = -1;
  if (distancia_cm > 6000) distancia_cm = -1; // por seguridad, si da valores absurdos
}

void imprimir_serial() {
  Serial.print(F("Humedad: "));
  if (hum < 0) Serial.print(F("ERROR"));
  else Serial.print(hum);
  Serial.print(F("%  Temperatura: "));
  if (tem < 0) Serial.print(F("ERROR"));
  else {
    Serial.print(tem);
    Serial.print(F("°C"));
  }
  Serial.print(F("  Distancia: "));
  if (distancia_cm < 0) Serial.println(F("Fuera de rango"));
  else {
    Serial.print(distancia_cm);
    Serial.println(F(" cm"));
  }
}

// Enviar trama XBee (Transmit Request 0x10) con payload de 3 bytes:
// [tem_byte][hum_byte][dist_byte]
void enviar_datos2() {
  // convertir a bytes; usar 0xFF para inválido
  uint8_t tem_b = (tem < 0) ? 0xFF : (uint8_t)tem;
  uint8_t hum_b = (hum < 0) ? 0xFF : (uint8_t)hum;

  uint8_t dist_b;
  if (distancia_cm < 0) {
    dist_b = 0xFF; // inválida
  } else {
    long d = distancia_cm;
    if (d > 254) d = 254; // saturar a 254 si es mayor
    dist_b = (uint8_t)d;  // un solo byte (0..254)
  }

  // LONGITUD del Frame Data: ahora 0x11 (17) porque añadimos 1 byte extra al payload
  // FrameData: 1(frame type) +1(frame id)+8(dest64)+2(dest16)+2(radius+opts)+3(payload)=17
  Serial.write(0x7E);
  Serial.write(0x00);
  Serial.write(0x11); // 17 bytes de Frame Data

  // Frame Data (empezando)
  Serial.write(0x10); // frame type
  Serial.write(0x01); // frame id

  // 64-bit dest (ejemplo: 00 00 00 00 00 00 00 00) -> ajusta si quieres una MAC concreta
  Serial.write(0x00);
  Serial.write(0x00);
  Serial.write(0x00);
  Serial.write(0x00);
  Serial.write(0x00);
  Serial.write(0x00);
  Serial.write(0x00);
  Serial.write(0x00);

  // 16-bit dest
  Serial.write(0xFF);
  Serial.write(0xFE);

  // radius y options
  Serial.write(0x00);
  Serial.write(0x00);

  // Payload RF: TEM, HUM, DIST(1 byte)
  Serial.write(tem_b);
  Serial.write(hum_b);
  Serial.write(dist_b);

  // calcular checksum: sumar todos los bytes del Frame Data (desde 0x10 hasta el último payload)
  unsigned long suma = 0;
  suma += 0x10;
  suma += 0x01;
  // sumar 64-bit dest
  suma += 0x00; suma += 0x00; suma += 0x00; suma += 0x00;
  suma += 0x00; suma += 0x00; suma += 0x00; suma += 0x00;
  // 16-bit dest
  suma += 0xFF; suma += 0xFE;
  // radius/options
  suma += 0x00; suma += 0x00;
  // payload
  suma += tem_b;
  suma += hum_b;
  suma += dist_b;

  uint8_t checksum = 0xFF - (suma & 0xFF);
  Serial.write(checksum);
}