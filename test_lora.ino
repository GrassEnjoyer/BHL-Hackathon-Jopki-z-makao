// TEST LoRa SX1278 — dla taga (ESP32 Dev Module) albo ratownika/przekaznika (ESP32-S3)
// Biblioteka: RadioLib 7.x. Monitor portu 115200.
//
// Krok 1: odczyt rejestru wersji ukladu bezposrednio przez SPI (0x12 = SX1278 odpowiada).
//         To od razu pokazuje, czy przewody SCK/MISO/MOSI/NSS i zasilanie sa dobre.
// Krok 2: start radia RadioLib (te same ustawienia co siec Vital-Tag Net).
// Krok 3: co ok. 3 s wysyla "TEST <nazwa> <nr>" i miedzy wysylkami nasluchuje.
//         Wgraj ten program na DWIE plytki (zmien NAZWA): kazda pokaze pakiety drugiej i ich sile (RSSI).
//
// >>> USTAW PLYTKE: <<<
#define PLYTKA_TAG      1   // ESP32 Dev Module (tag)
#define PLYTKA_S3       2   // ESP32-S3 (ratownik, przekaznik)
#define PLYTKA PLYTKA_TAG   // <-- zmien na PLYTKA_S3 dla ratownika/przekaznika
const char *NAZWA = "TAG";  // <-- np. "RATOWNIK", "PRZEKAZNIK"

#include <SPI.h>
#include <RadioLib.h>

#if PLYTKA == PLYTKA_TAG
const int P_SCK = 14, P_MISO = 35, P_MOSI = 13, P_NSS = 16, P_DIO0 = 17, P_RST = 4;
SX1278 radio = new Module(P_NSS, P_DIO0, P_RST, RADIOLIB_NC);
const char *OPIS_PINOW = "SCK D14, MISO D35, MOSI D13, NSS RX2 (GPIO16), DIO0 TX2 (GPIO17), RST D4";
#else
const int P_SCK = 12, P_MISO = 13, P_MOSI = 11, P_NSS = 10, P_DIO0 = 4, P_RST = 5, P_DIO1 = 6;
SX1278 radio = new Module(P_NSS, P_DIO0, P_RST, P_DIO1);
const char *OPIS_PINOW = "SCK 12, MISO 13, MOSI 11, NSS 10, DIO0 4, RST 5, DIO1 6";
#endif

volatile bool odebrano = false;
void IRAM_ATTR przerwanie() { odebrano = true; }
bool radioOK = false;
int licznik = 0;
unsigned long tWysylki = 0, odstep = 3000;

uint8_t czytajRejestr(uint8_t reg) {                // surowy odczyt SPI, bez RadioLib
  digitalWrite(P_NSS, LOW);
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  SPI.transfer(reg & 0x7F);
  uint8_t v = SPI.transfer(0x00);
  SPI.endTransaction();
  digitalWrite(P_NSS, HIGH);
  return v;
}

void setup() {
  Serial.begin(115200);
  delay(600);
  Serial.printf("\n=== TEST LoRa SX1278: %s ===\nPiny: %s\n", NAZWA, OPIS_PINOW);

  // krok 1: reset i odczyt wersji
  pinMode(P_RST, OUTPUT); digitalWrite(P_RST, LOW); delay(10); digitalWrite(P_RST, HIGH); delay(10);
  pinMode(P_NSS, OUTPUT); digitalWrite(P_NSS, HIGH);
  SPI.begin(P_SCK, P_MISO, P_MOSI, P_NSS);
  uint8_t wersja = czytajRejestr(0x42);
  Serial.printf("Krok 1: rejestr wersji = 0x%02X -> ", wersja);
  if (wersja == 0x12) Serial.println("OK, SX1278 odpowiada.");
  else if (wersja == 0x00) { Serial.println("ZLE: same zera. MISO nie podlaczone, brak 3,3 V na module albo zly NSS."); }
  else if (wersja == 0xFF) { Serial.println("ZLE: same jedynki. MISO wisi w powietrzu albo zly NSS / SCK."); }
  else Serial.println("DZIWNE: przypadkowa wartosc. Sprawdz MISO/MOSI (zamienione?) i luty.");

  // krok 2: RadioLib
  int st = radio.begin(433.175, 125.0, 7, 5, 0x5A, 10, 8, 0);
  Serial.printf("Krok 2: radio.begin = %d -> ", st);
  if (st == RADIOLIB_ERR_NONE) { Serial.println("OK"); radioOK = true; }
  else if (st == -2) Serial.println("BLAD -2: uklad nie znaleziony (patrz krok 1).");
  else Serial.println("BLAD: wklej ten numer Claude.");
  if (!radioOK) return;
  radio.setCRC(true);
  radio.setPacketReceivedAction(przerwanie);
  radio.startReceive();
  randomSeed(esp_random());
  odstep = 2500 + random(0, 1000);                 // rozne odstepy na dwoch plytkach = mniej kolizji
  Serial.println("Krok 3: nadaje co ok. 3 s i slucham. Antena podlaczona? Druga plytka z tym testem wlaczona?\n");
}

void loop() {
  if (!radioOK) { delay(1000); return; }

  if (odebrano) {
    odebrano = false;
    String s;
    int st = radio.readData(s);
    if (st == RADIOLIB_ERR_NONE)
      Serial.printf("  << ODEBRANO: \"%s\"  RSSI %.0f dBm, SNR %.1f dB\n", s.c_str(), radio.getRSSI(), radio.getSNR());
    else if (st == RADIOLIB_ERR_CRC_MISMATCH)
      Serial.println("  << odebrano uszkodzony pakiet (blad CRC)");
    radio.startReceive();
  }

  if (millis() - tWysylki > odstep) {
    tWysylki = millis();
    String msg = String("TEST ") + NAZWA + " " + String(licznik++);
    int st = radio.transmit(msg);
    Serial.printf(">> wyslano \"%s\" %s\n", msg.c_str(), st == RADIOLIB_ERR_NONE ? "ok" : "BLAD");
    odebrano = false;
    radio.startReceive();
  }
}
