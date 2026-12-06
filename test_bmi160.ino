// TEST AKCELEROMETRU BMI160 (albo MPU6050) — vital-tag, ESP32 Dev Module
// Bez bibliotek. Monitor portu 115200 albo Serial Plotter.
// Podlaczenie (jak w tagu): SDA -> D18, SCL -> D19, VIN -> 3V3, GND -> GND, SA0 -> GND (adres 0x68).
//
// Co pokazuje:
//  1. Skan magistrali D18/D19 i rozpoznanie ukladu (BMI160: ID 0xD1, MPU6050: ID 0x68).
//  2. Co 100 ms: przyspieszenie X, Y, Z [g] i dlugosc wektora (w spoczynku ok. 1,00 g).
//  3. Serial Plotter: linie ax, ay, az i "ruch" (zmiana przyspieszenia) - przyloz czujnik do klatki
//     piersiowej i oddychaj: na wykresie widac fale oddechu.

#include <Wire.h>

uint8_t adres = 0;
bool bmi = false;                // true = BMI160, false = MPU6050

bool zapisz(uint8_t reg, uint8_t v) {
  Wire1.beginTransmission(adres); Wire1.write(reg); Wire1.write(v);
  return Wire1.endTransmission() == 0;
}

bool czytaj(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire1.beginTransmission(adres); Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom(adres, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire1.read();
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== TEST BMI160 / MPU6050 (SDA D18, SCL D19) ===");
  Wire1.begin(18, 19, 100000);

  Serial.println("Skan magistrali:");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire1.beginTransmission(a);
    if (Wire1.endTransmission() == 0) { Serial.printf("   0x%02X\n", a); n++; if (a == 0x68 || a == 0x69) adres = a; }
  }
  if (!n) {
    Serial.println("   NIC. Sprawdz: SDA na D18, SCL na D19 (nie odwrotnie), VIN na 3V3, GND, luty.");
    return;
  }
  if (!adres) { Serial.println("Brak ukladu na 0x68/0x69. Sprawdz pin SA0 (do GND = 0x68)."); return; }

  uint8_t id = 0;
  czytaj(0x00, &id, 1);
  if (id == 0xD1) {
    bmi = true;
    Serial.printf("Znaleziono BMI160 na 0x%02X (ID 0x%02X)\n", adres, id);
    zapisz(0x7E, 0x11); delay(5);        // akcelerometr: tryb normalny
    zapisz(0x7E, 0x15); delay(80);       // zyroskop: tryb normalny
    zapisz(0x41, 0x03);                  // zakres +-2 g
    zapisz(0x40, 0x28);                  // 100 Hz
  } else {
    czytaj(0x75, &id, 1);
    if (id == 0x68 || id == 0x70 || id == 0x72) {
      Serial.printf("Znaleziono MPU6050 na 0x%02X (WHO_AM_I 0x%02X)\n", adres, id);
      zapisz(0x6B, 0x00);                // wybudzenie
      zapisz(0x1C, 0x00);                // +-2 g
    } else {
      Serial.printf("Nieznany uklad na 0x%02X (ID 0x%02X). Jesli ID = 0x00 lub 0xFF: problem z polaczeniem.\n", adres, id);
      adres = 0;
      return;
    }
  }
  Serial.println("Poloz czujnik nieruchomo: dlugosc wektora powinna wynosic ok. 1,00 g.\n");
}

float ruchEMA = 0, poprzedniaDl = 1;
unsigned long tDruk = 0;

void loop() {
  if (!adres) { delay(1000); return; }

  uint8_t b[6];
  int16_t x, y, z;
  bool ok;
  if (bmi) {
    ok = czytaj(0x12, b, 6);             // ACC: X, Y, Z, mlodszy bajt pierwszy
    x = (int16_t)(b[1] << 8 | b[0]); y = (int16_t)(b[3] << 8 | b[2]); z = (int16_t)(b[5] << 8 | b[4]);
  } else {
    ok = czytaj(0x3B, b, 6);             // MPU6050: starszy bajt pierwszy
    x = (int16_t)(b[0] << 8 | b[1]); y = (int16_t)(b[2] << 8 | b[3]); z = (int16_t)(b[4] << 8 | b[5]);
  }
  if (!ok) { Serial.println("BLAD odczytu I2C (luzny przewod?)"); delay(500); return; }

  float ax = x / 16384.0f, ay = y / 16384.0f, az = z / 16384.0f;
  float dl = sqrtf(ax * ax + ay * ay + az * az);
  ruchEMA = 0.9f * ruchEMA + 0.1f * fabsf(dl - poprzedniaDl) * 100;
  poprzedniaDl = dl;

  if (millis() - tDruk >= 100) {
    tDruk = millis();
    // format Serial Plottera: nazwa:wartosc
    Serial.printf("ax:%.3f,ay:%.3f,az:%.3f,dlugosc:%.3f,ruch:%.2f\n", ax, ay, az, dl, ruchEMA);
  }
  delay(10);
}
