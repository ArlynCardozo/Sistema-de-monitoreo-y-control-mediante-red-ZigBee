#include <Arduino.h>

HardwareSerial XBee(2);   // UART2 para la XBee

// Conexión ESP32 <-> XBee
// XBee TX -> ESP32 GPIO16
// XBee RX -> ESP32 GPIO17
const int XBEE_RX = 16;
const int XBEE_TX = 17;

// MAC del Router 2
const uint8_t ROUTER2_64[8] = {0x00, 0x13, 0xA2, 0x00, 0x42, 0x3D, 0x8A, 0x2F};

uint8_t frameBuffer[128];

unsigned long ultimoEnvio = 0;
const unsigned long intervaloEnvio = 10000; // 10 segundos

uint8_t tempActual = 0;
uint8_t humActual  = 0;
uint8_t distActual = 0;

// Estados leídos de botones/pines (D0, D1, D3)
int d0Actual = -1; // usamos int para permitir valor inicial "desconocido"
int d1Actual = -1;
int d3Actual = -1;

bool hayDatoValido = false;

bool leerTramaAPI(uint8_t *buffer, uint16_t &len) {
  unsigned long t0 = millis();

  // Buscar inicio de trama 0x7E
  while (millis() - t0 < 2000) {
    if (XBee.available() && XBee.peek() == 0x7E) break;
    if (XBee.available()) XBee.read();
  }

  if (!XBee.available()) return false;
  if (XBee.read() != 0x7E) return false;

  // Leer longitud
  t0 = millis();
  while (XBee.available() < 2 && millis() - t0 < 1000) {}
  if (XBee.available() < 2) return false;

  len = ((uint16_t)XBee.read() << 8) | XBee.read();

  if (len > sizeof(frameBuffer)) {
    while (XBee.available()) XBee.read();
    return false;
  }

  // Esperar frame completo + checksum
  t0 = millis();
  while (XBee.available() < (int)(len + 1) && millis() - t0 < 1000) {}
  if (XBee.available() < (int)(len + 1)) return false;

  for (uint16_t i = 0; i < len; i++) {
    buffer[i] = XBee.read();
  }

  uint8_t checksumRecibido = XBee.read();

  uint8_t suma = 0;
  for (uint16_t i = 0; i < len; i++) {
    suma += buffer[i];
  }

  uint8_t checksumCalculado = 0xFF - suma;

  if (checksumCalculado != checksumRecibido) {
    Serial.println("Checksum incorrecto");
    return false;
  }

  return true;
}

void imprimirHex(const uint8_t *buf, uint16_t len) {
  for (uint16_t i = 0; i < len; i++) {
    if (buf[i] < 16) Serial.print('0');
    Serial.print(buf[i], HEX);
    Serial.print(' ');
  }
  Serial.println();
}

const char* estadoTextoBool(bool v) {
  return v ? "HIGH (PULSADO)" : "LOW (LIBRE)";
}

void procesar0x90(const uint8_t *buf, uint16_t len) {
  // 0x90 = Receive Packet (tu trama de temp/hum/dist)
  if (len < 15) return;

  tempActual = buf[12];
  humActual  = buf[13];
  distActual = buf[14];
  hayDatoValido = true;

  Serial.print("0x90 -> Temp: ");
  Serial.print(tempActual);
  Serial.print(" °C  Hum: ");
  Serial.print(humActual);
  Serial.print("%  Dist: ");
  Serial.print(distActual);
  Serial.println(" cm");
}

void procesar0x92(const uint8_t *buf, uint16_t len) {
  // 0x92 = IO Data Sample Rx
  // Estructura (simplificada):
  // [0] = 0x92
  // [1..8] = 64-bit source
  // [9..10] = 16-bit source
  // [11] = receive options
  // [12] = samples (count, típicamente 1)
  // [13..14] = digital channel mask (MSB,LSB)
  // [15] = analog channel mask (bits)
  // [16..] = si hay digital channels => digital samples (MSB,LSB)
  //          luego valores analógicos de 2 bytes cada uno (si hay)

  Serial.print("0x92 recibido (I/O sample) desde: ");
  // imprimimos MAC origen
  for (int i = 1; i <= 8; i++) {
    if (buf[i] < 16) Serial.print('0');
    Serial.print(buf[i], HEX);
    if (i < 8) Serial.print(':');
  }

  Serial.print("  Bytes: ");
  imprimirHex(buf, len); // para debug

  // Verificamos que haya al menos hasta el analog mask (índice 15)
  if (len < 16) {
    Serial.println("Trama 0x92 demasiado corta para parsear masks/samples.");
    return;
  }

  uint8_t samplesCount = buf[12];
  uint16_t digitalMask = ((uint16_t)buf[13] << 8) | buf[14];
  uint8_t analogMask = buf[15];

  Serial.print("samples=");
  Serial.print(samplesCount);
  Serial.print("  digitalMask=0x");
  if (digitalMask < 0x1000) Serial.print('0');
  Serial.print(digitalMask, HEX);
  Serial.print("  analogMask=0x");
  if (analogMask < 16) Serial.print('0');
  Serial.println(analogMask, HEX);

  // Si digitalMask != 0 entonces habrá 2 bytes de digital sample a continuación (si samplesCount>0)
  int offset = 16; // índice donde comienza digital sample si existe
  if (digitalMask != 0 && len >= (offset + 2)) {
    uint16_t digitalSamples = ((uint16_t)buf[offset] << 8) | buf[offset + 1];

    // Extraer estados individuales (bit 0 = DIO0, bit1 = DIO1, bit3 = DIO3)
    bool d0 = (digitalSamples & (1 << 0)) != 0;
    bool d1 = (digitalSamples & (1 << 1)) != 0;
    bool d3 = (digitalSamples & (1 << 3)) != 0;

    // Mostrar y detectar cambios (solo imprimimos línea cuando cambie alguno, pero imprimimos la primera vez)
    bool cambio = false;
    if (d0Actual == -1 || d0Actual != (int)d0) cambio = true;
    if (d1Actual == -1 || d1Actual != (int)d1) cambio = true;
    if (d3Actual == -1 || d3Actual != (int)d3) cambio = true;

    d0Actual = (int)d0;
    d1Actual = (int)d1;
    d3Actual = (int)d3;

    if (cambio) {
      Serial.print("Estados digitales -> ");
      Serial.print("D0: ");
      Serial.print(d0 ? "1 " : "0 ");
      Serial.print(estadoTextoBool(d0));
      Serial.print("  |  D1: ");
      Serial.print(d1 ? "1 " : "0 ");
      Serial.print(estadoTextoBool(d1));
      Serial.print("  |  D3: ");
      Serial.print(d3 ? "1 " : "0 ");
      Serial.print(estadoTextoBool(d3));
      Serial.println();
    } else {
      // Si quieres ver todas las tramas aunque no cambien, coméntalo o cámbialo
      Serial.println("No hay cambio en estados digitales.");
    }
  } else {
    Serial.println("No hay canales digitales reportados en esta trama 0x92.");
  }
}

void procesar0x97(const uint8_t *buf, uint16_t len) {
  // 0x97 = Remote AT Command Response
  if (len < 15) return;

  Serial.print("0x97 recibido: ");
  imprimirHex(buf, len);

  uint8_t status = buf[14];

  Serial.print("Status = 0x");
  if (status < 16) Serial.print('0');
  Serial.println(status, HEX);

  if (status == 0x00) {
    Serial.println("OK: Router 2 acepto el cambio de D3");
  } else {
    Serial.println("Fallo: el comando remoto no se aplico");
  }
}

void procesar0x8B(const uint8_t *buf, uint16_t len) {
  Serial.print("0x8B recibido (Transmit Status): ");
  imprimirHex(buf, len);
}

void enviarD3(bool estadoAlto) {
  uint8_t parametro = estadoAlto ? 0x05 : 0x04; // 05 = HIGH, 04 = LOW

  uint8_t frameData[] = {
    0x17,                         // Remote AT Command Request
    0x01,                         // Frame ID
    ROUTER2_64[0], ROUTER2_64[1], ROUTER2_64[2], ROUTER2_64[3],
    ROUTER2_64[4], ROUTER2_64[5], ROUTER2_64[6], ROUTER2_64[7],
    0xFF, 0xFE,                   // 16-bit desconocida
    0x02,                         // Apply changes immediately
    'D', '3',                     // DIO3
    parametro                     // HIGH o LOW
  };

  uint8_t len = sizeof(frameData);
  uint8_t suma = 0;

  XBee.write(0x7E);
  XBee.write(0x00);
  XBee.write(len);

  for (uint8_t i = 0; i < len; i++) {
    XBee.write(frameData[i]);
    suma += frameData[i];
  }

  uint8_t checksum = 0xFF - suma;
  XBee.write(checksum);

  Serial.print("Enviado a D3: ");
  Serial.println(estadoAlto ? "HIGH" : "LOW");
}

void setup() {
  Serial.begin(115200);
  XBee.begin(9600, SERIAL_8N1, XBEE_RX, XBEE_TX);

  Serial.println("ESP32 coordinador lista");
}

void loop() {
  uint16_t len = 0;

  if (leerTramaAPI(frameBuffer, len)) {
    switch (frameBuffer[0]) {
      case 0x90:
        procesar0x90(frameBuffer, len);
        break;

      case 0x92:
        procesar0x92(frameBuffer, len);
        break;

      case 0x97:
        procesar0x97(frameBuffer, len);
        break;

      case 0x8B:
        procesar0x8B(frameBuffer, len);
        break;

      case 0x17:
        Serial.println("Recibi 0x17. Eso no deberia aparecer como trama entrante normal.");
        break;

      default:
        Serial.print("Trama no manejada: 0x");
        if (frameBuffer[0] < 16) Serial.print('0');
        Serial.println(frameBuffer[0], HEX);
        break;
    }
  }

  if (hayDatoValido && (millis() - ultimoEnvio >= intervaloEnvio)) {
    enviarD3(tempActual > 28);   // mayor a 28 °C prende el LED
    ultimoEnvio = millis();
  }
}