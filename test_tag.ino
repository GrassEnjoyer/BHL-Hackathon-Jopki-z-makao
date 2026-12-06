// JEDEN TEST CALEGO VITAL-TAGA: ekran, EKG, palec (tetno + SpO2), akcelerometr BMI160, LoRa, przyciski i glosnik
// ESP32 Dev Module, monitor portu 115200 (albo Serial Plotter w trybach EKG i RUCH).
// Biblioteki: SparkFun MAX3010x, RadioLib 7.x. Tylko do testow: bez snu.
// Po starcie: raport OK / BLAD dla kazdego modulu, potem tryby po kolei.
//
// Tryby zmieniaja sie same (EKRAN 10 s, EKG 60 s, PALEC 60 s, RUCH 20 s, LORA 30 s, PRZYCISKI 30 s).
// W monitorze portu (115200, New Line) wpisz: 1 EKRAN, 2 EKG, 3 PALEC, 4 RUCH, 5 LORA, 6 PRZYCISKI (zostaje na stale),
// a = znowu automatycznie. Przycisk START (D27 -> GND), jesli jest, tez przelacza tryby:
//   1. EKRAN  - test LCD: napis, kratki, licznik
//   2. EKG    - wartosc, tetno z EKG, status; Serial Plotter rysuje przebieg (surowy i po filtrach)
//   3. PALEC  - poziom IR, czy jest palec, tetno, SpO2
//   4. RUCH   - akcelerometr BMI160/MPU6050: X, Y, Z [g], dlugosc wektora (spoczynek ok. 1,00 g)
//   5. LORA   - nadaje "TEST TAG n" co 3 s i pokazuje pakiety odebrane (np. z test_lora na innej plytce)
//   6. PRZYCISKI - stan START (D27->GND), SOS (D26->3V3), GLOS (D15->3V3) na zywo + licznik nacisniec;
//               GLOS gra sygnal 1 kHz przez glosnik (D25 -> PAM8403, przekaznik HW-047 IN1 = D23).
//   W trybie PRZYCISKI przycisk START nie zmienia trybu (jest testowany).
// Podlaczenie jak w tagu: MAX30102 i LCD na D21/D22, BMI160 na D18/D19, AD8232: OUTPUT D34, LO- D32, LO+ D33,
// LoRa: SCK D14, MISO D35, MOSI D13, NSS RX2 (GPIO16), DIO0 TX2 (GPIO17), RST D4.

#include <Wire.h>
#include <math.h>
#include "MAX30105.h"
#include "heartRate.h"
#include <SPI.h>
#include <RadioLib.h>

MAX30105 sensor;
const int PRZYCISK = 27;
const long PROG_PALCA = 50000;
bool pulsOK = false, palec = false, aktywnyPomiar = true;
float BPM = 0;
int tryb = 0;                     // 0 ekran, 1 EKG, 2 palec, 3 ruch, 4 lora, 5 przyciski
const int TRYBY = 6;
const char *NAZWY[] = {"EKRAN", "EKG", "PALEC", "RUCH", "LORA", "PRZYCISKI"};
const int PIN_SOS = 26, PIN_GLOS = 15, PIN_AUDIO = 25, PIN_PRZEK = 23;
const bool PRZEK_NISKI = true;     // HW-047 zwykle wlacza sie stanem niskim

// ---------------- LCD (ten sam sterownik co w tagu) ----------------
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


bool lcdStart() {
  for (uint8_t a : {0x27, 0x3F}) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { bus = &Wire; adres = a; } }
  if (!bus) return false;
  delay(50);
  nibble(0x03, false); delay(5); nibble(0x03, false); delay(5); nibble(0x03, false); delay(1); nibble(0x02, false); delay(1);
  komenda(0x28); komenda(0x0C); komenda(0x01); komenda(0x06);
  return true;
}

// ====================================
// MODUL EKG - AD8232 (wersja 2)
// ====================================
// AD8232: OUTPUT -> GPIO34, LO- -> GPIO32, LO+ -> GPIO33 (+ 3V3, GND).
// Co poprawia jakosc wzgledem wersji 1:
//  1. Probkowanie dokladnie 250 Hz w osobnym zadaniu (rdzen 0), niezaleznie od pulsometru,
//     LCD, glosu i radia. Kazda probka = srednia z 4 odczytow ADC (mniej szumu).
//  2. Filtr wycinajacy 50 Hz (zaklocenia z sieci) i pasmo 5-15 Hz do wykrywania zalamka R
//     (usuwa plywanie linii podstawowej od oddechu i ruchu oraz szum miesni).
//  3. Detektor typu Pan-Tompkins: pochodna, kwadrat, calkowanie 150 ms i prog adaptacyjny,
//     ktory sam dopasowuje sie do amplitudy sygnalu (slaby sygnal tez jest wykrywany).
//  4. Tetno z EKG (mediana 5 ostatnich odstepow R-R): zapas, gdy pulsometr nie mierzy.
// Komunikat "w normie" = poprawny, regularny sygnal technicznie, NIE diagnoza.

const int EKG_PIN = 34;
const int LO_PLUS = 33;
const int LO_MINUS = 32;
const unsigned long HOLD_NORMY_MS = 3000;
const float EKG_FS = 250.0f;
const int EKG_MWI = 38;                     // okno calkowania 150 ms
const float EKG_PROG_MIN = 30.0f;           // minimalny prog: ponizej tego to szum, nie serce

volatile int wartoscEKG = 0;
volatile bool ekgKontakt = false;
volatile bool ekgNasycenie = false;
volatile unsigned long czasStartuEKG = 0;
volatile unsigned long ostatniR = 0;
volatile int poprawneRR = 0;
volatile float bpmEKG = 0;
volatile float ekgFiltr = 0;                // sygnal po filtrach (do wykresu)
volatile bool ekgResetProsba = false;
unsigned long ostatniaNorma = 0;
unsigned long poprzedniRR = 0;

// filtry (biquad): 0 = wyciecie 50 Hz, 1 = gornoprzepustowy 5 Hz, 2 = dolnoprzepustowy 15 Hz
float bqB[3][3], bqA[3][2], bqZ[3][2];
float mwiBuf[EKG_MWI];
int mwiPos = 0;
float mwiSuma = 0, dPrev1 = 0, dPrev2 = 0;
float spki = 0, npki = 0, progQRS = 0, pikMax = 0, poprzMwi = 0, uczMax = 0, uczSuma = 0;
int uczN = 0;
bool rosnie = false, obnizonyProg = false;
unsigned long rrHist[5];
int rrN = 0;
TaskHandle_t ekgZadanie = NULL;

void bqProjekt(int i, int typ, float f0, float Q) {
  float w = 2.0f * 3.14159265f * f0 / EKG_FS, c = cosf(w), s = sinf(w), al = s / (2.0f * Q), a0 = 1.0f + al;
  float b0, b1, b2;
  if (typ == 0)      { b0 = 1;               b1 = -2.0f * c;     b2 = 1; }                // wyciecie
  else if (typ == 1) { b0 = (1 + c) / 2.0f;  b1 = -(1 + c);      b2 = (1 + c) / 2.0f; }   // gornoprzep.
  else               { b0 = (1 - c) / 2.0f;  b1 = 1 - c;         b2 = (1 - c) / 2.0f; }   // dolnoprzep.
  bqB[i][0] = b0 / a0; bqB[i][1] = b1 / a0; bqB[i][2] = b2 / a0;
  bqA[i][0] = -2.0f * c / a0; bqA[i][1] = (1.0f - al) / a0;
  bqZ[i][0] = bqZ[i][1] = 0;
}

float bq(int i, float x) {
  float y = bqB[i][0] * x + bqZ[i][0];
  bqZ[i][0] = bqB[i][1] * x - bqA[i][0] * y + bqZ[i][1];
  bqZ[i][1] = bqB[i][2] * x - bqA[i][1] * y;
  return y;
}

void ekgStanStart() {                       // nowy sygnal: filtry i detektor od zera
  bqProjekt(0, 0, 50.0f, 8.0f);
  bqProjekt(1, 1, 5.0f, 0.707f);
  bqProjekt(2, 2, 15.0f, 0.707f);
  for (int i = 0; i < EKG_MWI; i++) mwiBuf[i] = 0;
  mwiPos = 0; mwiSuma = 0; dPrev1 = dPrev2 = 0;
  spki = npki = progQRS = pikMax = poprzMwi = uczMax = uczSuma = 0;
  uczN = 0; rosnie = false; obnizonyProg = false;
  rrN = 0; poprawneRR = 0; poprzedniRR = 0; ostatniR = 0; bpmEKG = 0;
}

void inicjalizacjaEKG() {

  pinMode(EKG_PIN, INPUT);
  pinMode(LO_PLUS, INPUT);
  pinMode(LO_MINUS, INPUT);

  analogReadResolution(10);
  analogSetPinAttenuation(EKG_PIN, ADC_11db);

  ekgStanStart();
}

void resetEKG() {

  ostatniaNorma = 0;

  if (ekgZadanie) { ekgResetProsba = true; return; }   // zadanie zresetuje sie samo

  wartoscEKG = 0; ekgKontakt = false; ekgNasycenie = false; czasStartuEKG = 0;
  ekgStanStart();
}

void zalamekR(unsigned long t) {

  if (ostatniR == 0) { ostatniR = t; return; }

  unsigned long RR = t - ostatniR;
  ostatniR = t;
  obnizonyProg = false;

  if (RR < 270) return;

  if (RR > 2000) { poprawneRR = 0; poprzedniRR = 0; rrN = 0; return; }

  if (poprzedniRR == 0 || fabs((float)RR - poprzedniRR) <= 0.35f * poprzedniRR) {
    if (poprawneRR < 10) poprawneRR++;
  } else {
    poprawneRR = 0;
  }
  poprzedniRR = RR;

  // tetno z mediany 5 ostatnich odstepow
  if (rrN < 5) rrHist[rrN++] = RR;
  else { for (int i = 0; i < 4; i++) rrHist[i] = rrHist[i + 1]; rrHist[4] = RR; }
  unsigned long s[5];
  for (int i = 0; i < rrN; i++) s[i] = rrHist[i];
  for (int i = 0; i < rrN; i++) for (int j = i + 1; j < rrN; j++) if (s[j] < s[i]) { unsigned long x = s[i]; s[i] = s[j]; s[j] = x; }
  if (rrN >= 3 && poprawneRR >= 2) bpmEKG = 60000.0f / s[rrN / 2];
}

void ekgKrok() {                            // jedna probka (wolane co 4 ms)

  if (ekgResetProsba) {
    ekgResetProsba = false;
    wartoscEKG = 0; ekgKontakt = false; ekgNasycenie = false;
    ekgStanStart();
  }

  unsigned long teraz = millis();

  if (digitalRead(LO_PLUS) == HIGH || digitalRead(LO_MINUS) == HIGH) {
    ekgKontakt = false; ekgNasycenie = false; wartoscEKG = 0;
    poprawneRR = 0; ostatniR = 0; bpmEKG = 0;
    return;
  }

  int x = (analogRead(EKG_PIN) + analogRead(EKG_PIN) + analogRead(EKG_PIN) + analogRead(EKG_PIN) + 2) / 4;
  wartoscEKG = x;

  if (x <= 5 || x >= 1018) {
    ekgNasycenie = true; ekgKontakt = true;
    poprawneRR = 0; ostatniR = 0; bpmEKG = 0;
    return;
  }

  if (!ekgKontakt || ekgNasycenie) {        // nowy kontakt: start od zera
    ekgKontakt = true; ekgNasycenie = false;
    czasStartuEKG = teraz;
    ostatniaNorma = 0;
    ekgStanStart();
  }

  // filtry -> pochodna -> kwadrat -> calkowanie 150 ms
  float y = bq(2, bq(1, bq(0, (float)x)));
  ekgFiltr = y;
  float d = y - dPrev2;
  dPrev2 = dPrev1; dPrev1 = y;
  float sq = d * d;
  mwiSuma += sq - mwiBuf[mwiPos];
  mwiBuf[mwiPos] = sq;
  mwiPos = (mwiPos + 1) % EKG_MWI;
  float m = mwiSuma / EKG_MWI;

  if (teraz - czasStartuEKG < 2000) {       // 2 s nauki amplitudy sygnalu
    if (teraz - czasStartuEKG > 300) { if (m > uczMax) uczMax = m; uczSuma += m; uczN++; }
    poprzMwi = m;
    return;
  }

  if (spki == 0) {
    spki = uczMax * 0.5f;
    npki = (uczN ? uczSuma / uczN : 0) * 0.5f;
    progQRS = npki + 0.25f * (spki - npki);
  }

  if (m > poprzMwi) { rosnie = true; pikMax = m; }
  else if (rosnie && m < poprzMwi) {        // szczyt sygnalu calkowanego
    rosnie = false;
    if (pikMax > max(progQRS, EKG_PROG_MIN) && (ostatniR == 0 || teraz - ostatniR > 250)) {
      spki = 0.125f * pikMax + 0.875f * spki;
      zalamekR(teraz);
    } else {
      npki = 0.125f * pikMax + 0.875f * npki;
    }
    progQRS = npki + 0.25f * (spki - npki);
  }
  poprzMwi = m;

  if (ostatniR != 0 && teraz - ostatniR > 1700 && !obnizonyProg) {   // zgubione uderzenie: obniz prog
    spki *= 0.5f; progQRS = npki + 0.25f * (spki - npki); obnizonyProg = true;
  }
  if (ostatniR != 0 && teraz - ostatniR > 3000) { bpmEKG = 0; poprawneRR = 0; }
}

void zadanieEKG(void *) {
  TickType_t t = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&t, pdMS_TO_TICKS(4));  // dokladnie 250 probek/s
    if (aktywnyPomiar) ekgKrok();
  }
}

void pomiarEKG() {                          // wolane z VitalTag(): uruchamia zadanie probkowania
  if (!ekgZadanie)
    xTaskCreatePinnedToCore(zadanieEKG, "ekg", 4096, NULL, 2, &ekgZadanie, 0);
}

// Tetno do raportu: pulsometr, a gdy nie mierzy - EKG
float tetnoBPM() {
  if (pulsOK && palec && BPM > 0) return BPM;
  if (ekgKontakt && !ekgNasycenie && bpmEKG > 0 && poprawneRR >= 3) return bpmEKG;
  return 0;
}


// ====================================
// OCENA TECHNICZNA SYGNALU EKG
// ====================================

const char* statusEKG() {

  if (!ekgKontakt)
    return "Brak kontaktu elektrod";

  if (ekgNasycenie)
    return "EKG nie w normie (sygnal)";

  unsigned long teraz = millis();

  // Minimum 3 zgodne odstepy RR

  bool norma = poprawneRR >= 3 &&
               teraz - ostatniR <= 2200;

  if (norma)
    ostatniaNorma = teraz;

  if (!norma && ostatniaNorma == 0 &&
      teraz - czasStartuEKG < 10000)
    return "Kalibracja...";

  // Zwloka: krotki artefakt nie zmienia komunikatu

  if (norma ||
      (ostatniaNorma != 0 &&
       teraz - ostatniaNorma <= HOLD_NORMY_MS))
    return "EKG w normie (sygnal)";

  return "EKG nie w normie (sygnal)";
}



// ====================================
// MODUL SpO2 (MAX30102: dioda czerwona + podczerwona)
// ====================================
// Metoda stosunku stosunkow: R = (AC_red/DC_red) / (AC_ir/DC_ir), okno ok. 4 s (100 probek/s).
// SpO2 = -45,060 R^2 + 30,354 R + 94,845 (krzywa z noty aplikacyjnej Maxim dla MAX3010x).
// Wynik dopiero po 2 zgodnych oknach (ok. 8 s z palcem). Bez kalibracji: wartosc orientacyjna,
// NIE wyrob medyczny. Odczyt diody czerwonej dodany obok IR; algorytm tetna bez zmian.

float dcRedS = 0, dcIrS = 0, acRed2S = 0, acIr2S = 0, spo2Ema = 0;
int nSpO2 = 0;
uint8_t spo2Dobre = 0;
uint8_t spo2Wynik = 255;        // 255 = brak pomiaru

void resetSpO2() {
  dcRedS = dcIrS = acRed2S = acIr2S = spo2Ema = 0;
  nSpO2 = 0; spo2Dobre = 0; spo2Wynik = 255;
}

void spo2Probka(long red, long ir) {

  if (ir < PROG_PALCA || ir >= 260000 || red <= 0) {   // brak palca lub przesterowanie
    resetSpO2();
    return;
  }

  if (dcIrS == 0) { dcIrS = ir; dcRedS = red; }
  dcIrS  += 0.02f * (ir  - dcIrS);
  dcRedS += 0.02f * (red - dcRedS);

  float aIr = ir - dcIrS, aRed = red - dcRedS;
  acIr2S += aIr * aIr; acRed2S += aRed * aRed;

  if (++nSpO2 < 400) return;                            // okno ok. 4 s

  float rmsIr = sqrtf(acIr2S / nSpO2), rmsRed = sqrtf(acRed2S / nSpO2);
  nSpO2 = 0; acIr2S = acRed2S = 0;

  if (rmsIr < 20 || dcIrS <= 0 || dcRedS <= 0) { spo2Dobre = 0; return; }   // za slaby puls
  float R = (rmsRed / dcRedS) / (rmsIr / dcIrS);
  if (R < 0.3f || R > 1.6f) { spo2Dobre = 0; return; }                       // ruch / artefakt

  float sp = -45.060f * R * R + 30.354f * R + 94.845f;
  if (sp > 100) sp = 100;
  if (sp < 70) { spo2Dobre = 0; return; }

  spo2Ema = spo2Dobre ? 0.6f * spo2Ema + 0.4f * sp : sp;
  if (spo2Dobre < 250) spo2Dobre++;
  if (spo2Dobre >= 2) spo2Wynik = (uint8_t)(spo2Ema + 0.5f);
}


// ---------------- tetno z palca (prosty detektor SparkFun) ----------------
float bpmPalca = 0, bpmSrednia = 0;
unsigned long ostatnieUderzenie = 0;
long irTeraz = 0;

void palecKrok() {
  if (!pulsOK) return;
  sensor.check();
  while (sensor.available()) {
    long ir = sensor.getFIFOIR();
    long red = sensor.getFIFORed();
    sensor.nextSample();
    irTeraz = ir;
    palec = ir >= PROG_PALCA && ir < 260000;
    spo2Probka(red, ir);
    if (!palec) { bpmPalca = 0; bpmSrednia = 0; continue; }
    if (checkForBeat(ir)) {
      unsigned long t = millis(), dt = t - ostatnieUderzenie;
      ostatnieUderzenie = t;
      float b = 60000.0f / dt;
      if (b > 30 && b < 220) { bpmPalca = b; bpmSrednia = bpmSrednia ? 0.75f * bpmSrednia + 0.25f * b : b; }
    }
  }
  if (millis() - ostatnieUderzenie > 3000) bpmSrednia = 0;
  BPM = bpmSrednia;
}

// ---------------- akcelerometr BMI160 / MPU6050 (Wire1: D18/D19) ----------------
uint8_t imuAdres = 0;
bool imuBmi = false;
float ax = 0, ay = 0, az = 0, aDl = 0;

bool imuZapisz(uint8_t reg, uint8_t v) {
  Wire1.beginTransmission(imuAdres); Wire1.write(reg); Wire1.write(v);
  return Wire1.endTransmission() == 0;
}
bool imuCzytaj(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire1.beginTransmission(imuAdres); Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom(imuAdres, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire1.read();
  return true;
}
const char *imuStart() {
  Wire1.begin(18, 19, 100000);
  for (uint8_t a : {0x68, 0x69}) { Wire1.beginTransmission(a); if (Wire1.endTransmission() == 0) { imuAdres = a; break; } }
  if (!imuAdres) return "BRAK (nic na 0x68/0x69: SDA D18, SCL D19, 3V3, GND)";
  uint8_t id = 0;
  imuCzytaj(0x00, &id, 1);
  if (id == 0xD1) { imuBmi = true; imuZapisz(0x7E, 0x11); delay(5); imuZapisz(0x7E, 0x15); delay(80); imuZapisz(0x41, 0x03); return "OK (BMI160)"; }
  imuCzytaj(0x75, &id, 1);
  if (id == 0x68 || id == 0x70 || id == 0x72) { imuZapisz(0x6B, 0x00); imuZapisz(0x1C, 0x00); return "OK (MPU6050)"; }
  imuAdres = 0;
  return "BLAD (uklad odpowiada, ale ID nieznane: sprawdz luty)";
}
bool imuKrok() {
  if (!imuAdres) return false;
  uint8_t b[6]; int16_t x, y, z;
  if (imuBmi) { if (!imuCzytaj(0x12, b, 6)) return false; x = (int16_t)(b[1] << 8 | b[0]); y = (int16_t)(b[3] << 8 | b[2]); z = (int16_t)(b[5] << 8 | b[4]); }
  else        { if (!imuCzytaj(0x3B, b, 6)) return false; x = (int16_t)(b[0] << 8 | b[1]); y = (int16_t)(b[2] << 8 | b[3]); z = (int16_t)(b[4] << 8 | b[5]); }
  ax = x / 16384.0f; ay = y / 16384.0f; az = z / 16384.0f;
  aDl = sqrtf(ax * ax + ay * ay + az * az);
  return true;
}

// ---------------- LoRa SX1278 ----------------
const int L_SCK = 14, L_MISO = 35, L_MOSI = 13, L_NSS = 16, L_DIO0 = 17, L_RST = 4;
SX1278 radio = new Module(L_NSS, L_DIO0, L_RST, RADIOLIB_NC);
volatile bool loraOdebrano = false;
void IRAM_ATTR loraPrzerwanie() { loraOdebrano = true; }
bool loraOK = false;
int loraNr = 0, loraOdebranych = 0;
float loraRssi = 0;
unsigned long tLora = 0;

uint8_t loraRejestr(uint8_t reg) {
  digitalWrite(L_NSS, LOW);
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  SPI.transfer(reg & 0x7F);
  uint8_t v = SPI.transfer(0x00);
  SPI.endTransaction();
  digitalWrite(L_NSS, HIGH);
  return v;
}
String loraStart() {
  pinMode(L_RST, OUTPUT); digitalWrite(L_RST, LOW); delay(10); digitalWrite(L_RST, HIGH); delay(10);
  pinMode(L_NSS, OUTPUT); digitalWrite(L_NSS, HIGH);
  SPI.begin(L_SCK, L_MISO, L_MOSI, L_NSS);
  uint8_t w = loraRejestr(0x42);
  if (w == 0x00) return "BLAD: wersja 0x00 (MISO D35, NSS GPIO16 albo brak 3,3 V)";
  if (w == 0xFF) return "BLAD: wersja 0xFF (MISO wisi, NSS albo SCK D14)";
  if (w != 0x12) { char b[64]; snprintf(b, sizeof(b), "BLAD: wersja 0x%02X (MISO/MOSI zamienione? luty)", w); return String(b); }
  int st = radio.begin(433.175, 125.0, 7, 5, 0x5A, 10, 8, 0);
  if (st != RADIOLIB_ERR_NONE) { char b[48]; snprintf(b, sizeof(b), "BLAD: radio.begin = %d", st); return String(b); }
  radio.setCRC(true);
  radio.setPacketReceivedAction(loraPrzerwanie);
  radio.startReceive();
  loraOK = true;
  return "OK (SX1278 0x12)";
}
void loraKrok() {
  if (!loraOK) return;
  if (loraOdebrano) {
    loraOdebrano = false;
    String s;
    int st = radio.readData(s);
    if (st == RADIOLIB_ERR_NONE) {
      loraOdebranych++; loraRssi = radio.getRSSI();
      if (tryb == 4) Serial.printf("  << ODEBRANO: \"%s\"  RSSI %.0f dBm\n", s.c_str(), loraRssi);
    }
    radio.startReceive();
  }
  if (tryb == 4 && millis() - tLora > 3000) {
    tLora = millis();
    String msg = String("TEST TAG ") + String(loraNr++);
    int st = radio.transmit(msg);
    Serial.printf(">> wyslano \"%s\" %s\n", msg.c_str(), st == RADIOLIB_ERR_NONE ? "ok" : "BLAD");
    loraOdebrano = false;
    radio.startReceive();
  }
}

// ---------------- przyciski i glosnik ----------------
int nStart = 0, nSos = 0, nGlos = 0;
bool pStart = HIGH, pSos = LOW, pGlos = LOW;

void przekaznik(bool on) { digitalWrite(PIN_PRZEK, (on ^ PRZEK_NISKI) ? HIGH : LOW); }

void beep(int ms) {                          // sygnal 1 kHz z DAC (prostokat), z wlaczeniem wzmacniacza
  przekaznik(true);
  dacWrite(PIN_AUDIO, 128);
  delay(150);
  unsigned long t0 = millis();
  while (millis() - t0 < (unsigned long)ms) {
    dacWrite(PIN_AUDIO, 128 + 60); delayMicroseconds(500);
    dacWrite(PIN_AUDIO, 128 - 60); delayMicroseconds(500);
  }
  dacWrite(PIN_AUDIO, 128);
  delay(30);
  przekaznik(false);
}

void przyciskiKrok() {
  bool s = digitalRead(PRZYCISK), o = digitalRead(PIN_SOS), g = digitalRead(PIN_GLOS);
  if (s == LOW && pStart == HIGH) { nStart++; Serial.println("  START nacisniety"); }
  if (o == HIGH && pSos == LOW)   { nSos++;   Serial.println("  SOS nacisniety"); }
  if (g == HIGH && pGlos == LOW)  { nGlos++;  Serial.println("  GLOS nacisniety -> sygnal w glosniku"); beep(400); }
  pStart = s; pSos = o; pGlos = g;
}

// ---------------- tryby ----------------
void ekranTest() {
  napisz(0, "TEST EKRANU");
  napisz(1, "Vital-Tag ID 3");
  delay(1500);
  char p[17]; memset(p, 0xFF, 16); p[16] = 0;
  napisz(0, p); napisz(1, p);
  delay(1500);
  for (int i = 0; i < 2; i++) { podswietlenie(false); delay(300); podswietlenie(true); delay(300); }
}

bool autoTryb = true;
unsigned long czasTrybu = 0;
const unsigned long CZAS_TRYBU[] = {10000, 60000, 60000, 20000, 30000, 30000};

void ustawTryb(int nowy) {
  tryb = (nowy + TRYBY - 1) % TRYBY;   // zmienTryb() przejdzie do 'nowy'
}

void zmienTryb() {
  tryb = (tryb + 1) % TRYBY;
  czasTrybu = millis();
  Serial.printf("\n===== TRYB: %s =====\n", NAZWY[tryb]);
  if (bus) { komenda(0x01); napisz(0, NAZWY[tryb]); napisz(1, autoTryb ? "tryb automat." : "wybrany recznie"); }
  delay(600);
  if (tryb == 0 && bus) ekranTest();
  if (tryb == 1) { resetEKG(); Serial.println("Przyklej elektrody (RA, LA, RL). Nie ruszaj sie. Otworz Serial Plotter."); }
  if (tryb == 2) { resetSpO2(); Serial.println("Przyloz palec do czujnika, lekko, bez ruchu. SpO2 po ok. 8 s."); }
  if (tryb == 3) Serial.println("Poloz nieruchomo: dlugosc ok. 1,00 g. Przechyl: zmieniaja sie X, Y, Z. Serial Plotter pokaze wykres.");
  if (tryb == 5) Serial.println("Naciskaj START, SOS i GLOS. Nienacisniete: START=1, SOS=0, GLOS=0. GLOS zagra sygnal.");
  if (tryb == 4) Serial.println(loraOK ? "Nadaje co 3 s. Na drugiej plytce wgraj test_lora, zeby zobaczyc odbior w obie strony." : "LoRa nie wystartowala (patrz raport startowy).");
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println("\n=== TEST SPRZETU VITAL-TAGA ===\nTryby zmieniaja sie same. Wpisz 1 EKRAN, 2 EKG, 3 PALEC, 4 RUCH, 5 LORA, 6 PRZYCISKI albo a (automat).");
  pinMode(PRZYCISK, INPUT_PULLUP);
  pinMode(PIN_SOS, INPUT_PULLDOWN);
  pinMode(PIN_GLOS, INPUT_PULLDOWN);
  pinMode(PIN_PRZEK, OUTPUT); przekaznik(false);
  Wire.begin(21, 22, 100000);
  Serial.println(lcdStart() ? "LCD: OK" : "LCD: BRAK (0x27/0x3F) - sprawdz SDA/SCL/VCC");
  pulsOK = sensor.begin(Wire, I2C_SPEED_STANDARD);
  if (pulsOK) sensor.setup(0x1F, 4, 2, 400, 411, 4096);
  Serial.println(pulsOK ? "MAX30102: OK" : "MAX30102: BRAK - sprawdz SDA/SCL/VIN");
  inicjalizacjaEKG();
  pomiarEKG();                                 // uruchamia probkowanie EKG 250 Hz
  delay(50);
  Serial.printf("AD8232 (EKG): %s\n", (digitalRead(LO_PLUS) || digitalRead(LO_MINUS)) ? "OK, elektrody NIE przyklejone (normalne bez elektrod)" : "OK, elektrody podlaczone");
  Serial.printf("BMI160: %s\n", imuStart());
  Serial.printf("LoRa: %s\n", loraStart().c_str());
  Serial.printf("Przyciski teraz: START=%d (1 = puszczony), SOS=%d, GLOS=%d (0 = puszczone)\n",
                digitalRead(PRZYCISK), digitalRead(PIN_SOS), digitalRead(PIN_GLOS));
  Serial.println("--------------------------------------");
  tryb = TRYBY - 1; zmienTryb();               // start od trybu EKRAN
}

unsigned long tWysw = 0, tPlot = 0, tPrzycisk = 0;
bool poprzedni = HIGH;

void loop() {
  while (Serial.available()) {                 // wybor trybu z monitora portu
    char c = (char)Serial.read();
    if (c >= '1' && c <= '6') { autoTryb = false; ustawTryb(c - '1'); zmienTryb(); }
    else if (c == 'a' || c == 'A') { autoTryb = true; Serial.println("Tryb automatyczny."); }
  }
  if (autoTryb && millis() - czasTrybu > CZAS_TRYBU[tryb]) zmienTryb();

  bool st = digitalRead(PRZYCISK);
  if (tryb != 5 && st == LOW && poprzedni == HIGH && millis() - tPrzycisk > 300) { tPrzycisk = millis(); zmienTryb(); }
  poprzedni = st;

  palecKrok();
  loraKrok();
  unsigned long t = millis();

  if (tryb == 5) {
    przyciskiKrok();
    if (t - tWysw >= 200 && bus) {
      tWysw = t; char a[17], b[17];
      snprintf(a, sizeof(a), "ST%s SOS%s GL%s", digitalRead(PRZYCISK) == LOW ? "*" : "-", digitalRead(PIN_SOS) ? "*" : "-", digitalRead(PIN_GLOS) ? "*" : "-");
      snprintf(b, sizeof(b), "%d / %d / %d", nStart, nSos, nGlos);
      napisz(0, a); napisz(1, b);
    }
  }

  if (tryb == 3 && t - tWysw >= 100) {
    tWysw = t;
    if (imuKrok()) {
      Serial.printf("ax:%.3f,ay:%.3f,az:%.3f,dlugosc:%.3f\n", ax, ay, az, aDl);
      static unsigned long tl = 0;
      if (bus && t - tl > 500) { tl = t; char a[17], b[17]; snprintf(a, sizeof(a), "X%.2f Y%.2f", ax, ay); snprintf(b, sizeof(b), "Z%.2f |%.2fg", az, aDl); napisz(0, a); napisz(1, b); }
    } else if (bus) { napisz(0, "RUCH: BLAD I2C"); napisz(1, "D18/D19?"); }
  }

  if (tryb == 4 && t - tWysw >= 1000 && bus) {
    tWysw = t; char a[17], b[17];
    snprintf(a, sizeof(a), "LoRa %s", loraOK ? "OK" : "BLAD");
    if (loraOdebranych) snprintf(b, sizeof(b), "odb %d %ddBm", loraOdebranych, (int)loraRssi); else snprintf(b, sizeof(b), "wysl %d odb 0", loraNr);
    napisz(0, a); napisz(1, b);
  }

  if (tryb == 0) {
    if (t - tWysw >= 1000 && bus) {
      tWysw = t; char w[17];
      snprintf(w, sizeof(w), "Czas: %lu s", (unsigned long)(t / 1000));
      napisz(0, "Ekran OK"); napisz(1, w);
    }
  }

  if (tryb == 1) {
    if (t - tPlot >= 8) {                     // Serial Plotter: ok. 125 punktow/s
      tPlot = t;
      Serial.printf("EKG:%d,po_filtrach:%d\n", (int)wartoscEKG, (int)(ekgFiltr + 512));   // filtr przesuniety o 512 dla czytelnosci
    }
    if (t - tWysw >= 1000) {
      tWysw = t; char a[17], b[17];
      const char *s = statusEKG();
      if (!ekgKontakt) snprintf(a, sizeof(a), "EKG: brak elektr");
      else snprintf(a, sizeof(a), "EKG %d", (int)wartoscEKG);
      if (bpmEKG > 0 && poprawneRR >= 3) snprintf(b, sizeof(b), "Tetno %d %s", (int)(bpmEKG + 0.5f), s[4] == 'w' ? "OK" : "NIE");
      else snprintf(b, sizeof(b), "%s", ekgKontakt ? (s[0] == 'K' ? "Kalibracja..." : "Szukam R...") : "Przyklej elektr");
      if (bus) { napisz(0, a); napisz(1, b); }
    }
  }

  if (tryb == 2 && t - tWysw >= 1000) {
    tWysw = t; char a[17], b[17];
    if (!pulsOK) { snprintf(a, sizeof(a), "MAX30102 brak"); snprintf(b, sizeof(b), "sprawdz kable"); }
    else if (!palec) { snprintf(a, sizeof(a), "IR %ld", irTeraz); snprintf(b, sizeof(b), "Przyloz palec"); }
    else {
      snprintf(a, sizeof(a), "Tetno %s", BPM > 0 ? String((int)(BPM + 0.5f)).c_str() : "...");
      if (spo2Wynik == 255) snprintf(b, sizeof(b), "SpO2 ...");
      else snprintf(b, sizeof(b), "SpO2 %u%%", spo2Wynik);
    }
    if (bus) { napisz(0, a); napisz(1, b); }
    Serial.printf("IR=%ld palec=%s tetno=%d SpO2=%s\n", irTeraz, palec ? "tak" : "nie", (int)(BPM + 0.5f),
                  spo2Wynik == 255 ? "--" : String(spo2Wynik).c_str());
  }
}
