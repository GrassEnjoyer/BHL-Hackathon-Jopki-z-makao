// TEST LINII LCD: ktory przewod miedzy modulem I2C a wyswietlaczem nie dziala?
// ESP32 Dev Module, monitor 115200. Modul I2C: SDA D21, SCL D22 (albo D18/D19), VCC -> VIN.
//
// Program po kolei ustawia JEDNA linie w stan wysoki na 4 s (pozostale niskie).
// Multimetr na V= 20: czarna sonda na GND (pin 1 wyswietlacza, VSS),
// czerwona na pin wyswietlacza podany w monitorze. Powinno byc ok. 4-5 V,
// a na tym samym pinie w czasie testu INNEJ linii ok. 0 V.
// Pin, ktory nie zmienia napiecia = zly lub przerwany przewod (albo zimny lut).

#include <Wire.h>

TwoWire *bus = nullptr;
uint8_t adres = 0;

struct Linia { uint8_t bit; const char *nazwa; int pinLcd; };
const Linia LINIE[] = {
  {0x01, "RS", 4}, {0x02, "RW", 5}, {0x04, "E", 6}, {0x08, "podswietlenie (A/K)", 15},
  {0x10, "D4", 11}, {0x20, "D5", 12}, {0x40, "D6", 13}, {0x80, "D7", 14},
};

void ustaw(uint8_t b) { bus->beginTransmission(adres); bus->write(b); bus->endTransmission(); }

bool znajdz(TwoWire &w) {
  for (uint8_t a : {0x27, 0x3F}) { w.beginTransmission(a); if (w.endTransmission() == 0) { bus = &w; adres = a; return true; } }
  return false;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(21, 22, 100000);
  Wire1.begin(18, 19, 100000);
  if (!znajdz(Wire) && !znajdz(Wire1)) { Serial.println("BRAK modulu I2C (0x27/0x3F)."); return; }
  Serial.printf("\nModul I2C na 0x%02X. Mierz napiecie na pinach WYSWIETLACZA wzgledem pinu 1 (VSS).\n", adres);
  Serial.println("Pin 2 (VDD) powinien miec ok. 5 V przez caly czas.\n");
}

void loop() {
  if (!bus) { delay(1000); return; }
  for (const Linia &l : LINIE) {
    ustaw(l.bit);
    Serial.printf(">>> Teraz WYSOKI: %-20s -> pin %2d wyswietlacza powinien miec ok. 5 V (pozostale ok. 0 V)\n", l.nazwa, l.pinLcd);
    delay(4000);
  }
  ustaw(0);
  Serial.println("--- wszystkie linie niskie przez 4 s (kazdy z pinow 4,5,6,11-14 ok. 0 V) ---\n");
  delay(4000);
}
