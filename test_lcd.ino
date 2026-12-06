// TEST WYSWIETLACZA LCD 16x2 (modul I2C PCF8574) — vital-tag, ESP32 Dev Module
// Bez bibliotek. Monitor portu: 115200.
// Podlaczenie: SDA -> D21, SCL -> D22 (albo SDA -> D18, SCL -> D19), VCC -> VIN (5 V), GND -> GND.
//
// Co robi:
//  1. Skanuje obie magistrale I2C i wypisuje wszystkie znalezione urzadzenia.
//  2. Znajduje LCD (0x27 lub 0x3F) i go inicjalizuje.
//  3. Test: napis, wszystkie pola znakow, miganie podswietlenia, licznik sekund.
// Swieci, ale nie ma znakow? Pokrec niebieskim potencjometrem (kontrast) z tylu modulu.

#include <Wire.h>

const uint8_t LCD_RS = 0x01, LCD_EN = 0x04, LCD_BL = 0x08;
TwoWire *bus = nullptr;
uint8_t adres = 0;
uint8_t bl = LCD_BL;

void wyslij(uint8_t b) {
  bus->beginTransmission(adres);
  bus->write(b);
  bus->endTransmission();
}

void nibble(uint8_t n, bool rs) {
  uint8_t b = (uint8_t)((n << 4) | bl | (rs ? LCD_RS : 0));
  wyslij(b | LCD_EN);
  delayMicroseconds(1);
  wyslij(b);
  delayMicroseconds(50);
}

void bajt(uint8_t v, bool rs) {
  nibble(v >> 4, rs);
  nibble(v & 0x0F, rs);
}

void komenda(uint8_t c) { bajt(c, false); if (c <= 0x03) delay(2); }

void napisz(uint8_t w, const char *t) {
  komenda(w == 0 ? 0x80 : 0xC0);
  bool koniec = false;
  for (int i = 0; i < 16; i++) {
    if (!t[i]) koniec = true;
    bajt(koniec ? ' ' : (uint8_t)t[i], true);
  }
}

void podswietlenie(bool on) { bl = on ? LCD_BL : 0; wyslij(bl); }

int skanuj(TwoWire &w, const char *nazwa) {
  int n = 0;
  Serial.printf("Magistrala %s:\n", nazwa);
  for (uint8_t a = 1; a < 127; a++) {
    w.beginTransmission(a);
    if (w.endTransmission() == 0) {
      n++;
      const char *co = (a == 0x27 || a == 0x3F) ? "LCD (PCF8574)" :
                       (a == 0x57) ? "MAX30102" :
                       (a == 0x68 || a == 0x69) ? "BMI160 / MPU6050" : "inne";
      Serial.printf("   0x%02X  %s\n", a, co);
      if ((a == 0x27 || a == 0x3F) && !bus) { bus = &w; adres = a; }
    }
  }
  if (!n) Serial.println("   (nic)");
  return n;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== TEST LCD 16x2 ===");
  Wire.begin(21, 22, 100000);
  Wire1.begin(18, 19, 100000);
  skanuj(Wire, "Wire  (SDA D21, SCL D22)");
  skanuj(Wire1, "Wire1 (SDA D18, SCL D19)");

  if (!bus) {
    Serial.println("\nBRAK LCD. Sprawdz po kolei:");
    Serial.println(" 1. SDA i SCL nie sa zamienione (zamien i sprobuj jeszcze raz)");
    Serial.println(" 2. VCC modulu na VIN (5 V), GND na GND");
    Serial.println(" 3. luty na pinach modulu I2C i ESP32 (multimetr: przejscie)");
    Serial.println(" 4. nic nie jest zwarte z sasiednim pinem");
    return;
  }
  Serial.printf("\nLCD na adresie 0x%02X (%s). Inicjalizacja...\n", adres, bus == &Wire ? "D21/D22" : "D18/D19");

  delay(50);
  nibble(0x03, false); delay(5);
  nibble(0x03, false); delay(5);
  nibble(0x03, false); delay(1);
  nibble(0x02, false); delay(1);
  komenda(0x28);   // 4 bity, 2 wiersze
  komenda(0x0C);   // wlaczony, bez kursora
  komenda(0x01);   // czyszczenie
  komenda(0x06);   // kierunek wpisywania

  napisz(0, "Vital-Tag ID 3");
  napisz(1, "LCD dziala!");
  Serial.println("Na ekranie: 'Vital-Tag ID 3' / 'LCD dziala!'");
  delay(2500);

  Serial.println("Test wszystkich pol (pelne kratki)...");
  char pelne[17]; memset(pelne, 0xFF, 16); pelne[16] = 0;
  napisz(0, pelne); napisz(1, pelne);
  delay(2000);

  Serial.println("Test podswietlenia: 3x miganie...");
  for (int i = 0; i < 3; i++) { podswietlenie(false); delay(400); podswietlenie(true); delay(400); }

  napisz(0, "P:74 O:18 E:OK");
  napisz(1, "ZIELONY     A:OK");
  Serial.println("Przyklad ekranu taga. Za 3 s licznik sekund.");
  delay(3000);
  Serial.println("Test zakonczony. Ekran pokazuje licznik.");
}

void loop() {
  if (!bus) { delay(1000); return; }
  static uint32_t t = 0;
  if (millis() - t >= 1000) {
    t = millis();
    char w[17];
    snprintf(w, sizeof(w), "Czas: %lu s", (unsigned long)(millis() / 1000));
    napisz(0, "Test LCD OK");
    napisz(1, w);
  }
}
