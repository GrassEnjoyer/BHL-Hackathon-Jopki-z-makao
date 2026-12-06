// =====================================================================
// WEZEL PACJENTA v4 — Vital-Tag Net. JEDEN program na dwie plytki:
//   * ESP32 Dev Module (ESP-WROOM-32)  -> VITAL-TAG, ID 3: pomiary + LCD + przyciski + GPS + przekazywanie
//   * ESP32S3 Dev Module (Waveshare)   -> PRZEKAZNIK pokazowy, ID 2: tylko bateria, LoRa i ESP,
//                                         ten sam kod, czujniki wylaczone, samo przekazywanie
// Plytke rozpoznaje kompilator (wybor plytki w Arduino IDE), nic nie trzeba przelaczac.
// Kazdy tag jest przekaznikiem. Pakiety niosa "budzik" (kiedy nadawca odezwie sie znowu), wiec
// odbiorcy spia do zapowiedzianej chwili; zdarzenia pilne: nasluch co 30 s.
// Pomiary: algorytmy oryginalnego vital-taga bez zmian (puls MAX30102, oddech z IMU, EKG AD8232),
// do raportu ida tylko prawdziwe wartosci, odsiane z artefaktow (zakresy fizjologiczne + powtorka
// pomiaru przy nietypowym skoku). Brak pomiaru = "brak".
// Biblioteki: RadioLib 7.x, SparkFun MAX3010x.
// =====================================================================

#include <Wire.h>
#include <SPI.h>
#include <RadioLib.h>
#include "MAX30105.h"
#include "heartRate.h"
#include <math.h>
#include <esp_log.h>
#include <string.h>
#include <esp_sleep.h>
#include <driver/gpio.h>

#if CONFIG_IDF_TARGET_ESP32S3
// ---- PRZEKAZNIK pokazowy: ESP32-S3, SX1278 SCK 12, MISO 13, MOSI 11, NSS 10, DIO0 4, RST 5, DIO1 6 ----
const bool CZUJNIKI = false;
const uint8_t MY_ID = 2;
const uint8_t ALLOWED[] = {1, 3};       // demo: slyszy ratownika (1) i tag (3)
const int PIN_LORA_SCK = 12, PIN_LORA_MISO = 13, PIN_LORA_MOSI = 11;
const int PIN_LORA_NSS = 10, PIN_LORA_DIO0 = 4, PIN_LORA_RST = 5, PIN_LORA_DIO1 = 6;
#else
// ---- VITAL-TAG: ESP32 DevKit, SX1278 SCK 14, MISO 35, MOSI 13, NSS 16, DIO0 17, RST 4 (omija I2C, EKG, przyciski) ----
const bool CZUJNIKI = true;
const uint8_t MY_ID = 3;
const uint8_t ALLOWED[] = {2};          // demo: tylko przez przekaznik (2)
const int PIN_LORA_SCK = 14, PIN_LORA_MISO = 35, PIN_LORA_MOSI = 13;
const int PIN_LORA_NSS = 16, PIN_LORA_DIO0 = 17, PIN_LORA_RST = 4, PIN_LORA_DIO1 = RADIOLIB_NC;
#endif
const bool ENFORCE_TOPOLOGY = false;    // false = kazdy slyszy kazdego (siec mesh); true = demo tylko przez ALLOWED
const bool MA_AKCELEROMETR = false;     // BMI160 usuniety z taga: bez oddechu i ruchu, okno pomiaru 20 s.
                                        // true = akcelerometr na D18/D19 (oddech z kalibracja, okno 33 s)
SX1278 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO0, PIN_LORA_RST, PIN_LORA_DIO1);

// =====================================================================
// ===  VTN v4: WSPOLNY PROTOKOL (identyczny na ratowniku, przekazniku i tagu)
// =====================================================================
// 1) Kodowanie: kazde pole pakietu jest zapisane statycznym kodem prefiksowym
//    (Huffman z bitami dodatkowymi, jak w DEFLATE). Krotkie kody dla wartosci
//    najczestszych, kod ucieczki + surowe bity dla rzadkich. Bezstratne:
//    decode(encode(x)) == x dla kazdej wartosci 0..255.
//    Tablice kodow zna kazdy wezel, wiec nie wysylamy drzewa Huffmana
//    (przy 8 bajtach danych drzewo byloby wieksze niz same dane).
// 2) Energia, "budzik w pakiecie": kazdy pakiet DANE/ALARM/BEACON niesie pole `nast`
//    = za ile sekund nadawca odezwie sie znowu. Odbiorca nastawia budzik i budzi sie
//    dokladnie wtedy (okno +-3 % + 1,5 s, CAD co 1 s), a nadawca uzywa krotkiej preambuly
//    (ok. 1,1 s zamiast 11 s). Zdarzenia nieplanowane (SOS, czarny, komendy, pierwszy kontakt,
//    zgubiona synchronizacja) ida dluga preambula (ok. 31 s); na nie kazdy wezel sprawdza kanal co 30 s.
//    (stary opis v3:) kazdy wezel (ratownik, tag, przekaznik) spi i co LPL_MS budzi radio
//    na krotki CAD (wykrycie preambuly, ok. 2 ms). Nadawca pakietow DANE/ALARM/
//    BEACON wysyla preambule dluzsza niz LPL_MS, wiec spiacy odbiornik zawsze
//    ja zlapie. Potwierdzenia (ACK) maja krotka preambule, bo nadawca czeka.
// 3) Niezawodnosc: potwierdzenie na kazdym skoku (hop-by-hop ACK) i do 4 prob.
// =====================================================================


// ---- radio: TE SAME wartosci na wszystkich wezlach ----
const float    FREQ_MHZ  = 433.175;
const uint8_t  SYNC_WORD = 0x5A;
const int8_t   TX_DBM    = 10;
const float    BW_KHZ    = 125.0;
const uint8_t  SF        = 7;
const uint8_t  CR        = 5;

const uint32_t LPL_MS    = 30000;   // co ile spiacy wezel sprawdza kanal na zdarzenia PILNE (30 s)
// TRYB_DEMO = 1: pokaz/testy. Wszystkie pakiety z krotka preambula (jak sprawdzony ping-pong), odbiornik slucha
// CIAGLE (tag nie usypia radia, ratownik nie wylacza czuwania). Zuzycie pradu wysokie. TRYB_DEMO = 0: tryb
// oszczedny (dluga preambula + CAD co 30 s + budzik w pakiecie), opisany w dokumentacji, jeszcze niesprawdzony na sprzecie.
#ifndef TRYB_DEMO
#define TRYB_DEMO 1
#endif
#if TRYB_DEMO
const uint16_t PRE_LONG  = 8;
const uint16_t PRE_SCHED = 8;
const uint16_t PRE_RX    = 8;
const uint16_t PRE_SHORT = 8;
#else
const uint16_t PRE_LONG  = 29800;   // preambula PILNA (1 symbol SF7/125 kHz = 1,024 ms): 30,5 s > LPL_MS
const uint16_t PRE_SCHED = 1100;    // preambula PLANOWA: 1,13 s > krok CAD w oknie (1 s)
const uint16_t PRE_RX    = 65535;   // ODBIOR: maksymalna preambula
const uint16_t PRE_SHORT = 8;       // preambula ACK
#endif
const uint32_t KROK_OKNA_MS = 1000; // co ile CAD w oknie oczekiwania na zapowiedziany pakiet       // preambula ACK i odbiornik
const uint32_t ACK_WAIT_MS = 400;   // ile nadawca czeka na ACK
const uint8_t  TRIES     = 4;       // proby wyslania DANE/ALARM
const uint8_t  TTL_START = 6;

// ---- typy, kategorie, statusy ----
enum : uint8_t { T_DATA = 0, T_ALARM = 1, T_BEACON = 2, T_ACK = 3, T_CMD = 4 };
enum : uint8_t { K_ZIELONY = 0, K_ZOLTY = 1, K_CZERWONY = 2, K_BRAK = 3, K_CZARNY = 4, K_SOS = 5 };   // SOS = pacjent wcisnal przycisk
enum : uint8_t { E_OK = 0, E_NIE = 1, E_BRAK = 2, E_KALIB = 3 };
enum : uint8_t { CMD_RAPORT = 1, CMD_PRZYJETE = 2 };   // RAPORT: "hej, dajcie info" (pomiar i raport teraz), PRZYJETE: "Ratownik w drodze" na LCD
const double POZ_SKALA = 100000.0;  // pozycja w 1e-5 stopnia (ok. 1,1 m)
const uint8_t NONE    = 255;        // brak pomiaru (hr, resp, spo2, bat)
const uint8_t HOP_UNK = 7;          // hop nieznany

const char *KAT[] = {"ZIELONY", "ZOLTY", "CZERWONY", "BRAK DANYCH", "CZARNY", "SOS"};
const char *EKGS[] = {"w normie", "NIE w normie", "brak elektrod", "kalibracja"};

struct Pkt {
  uint8_t type = T_DATA, src = 0, seq = 0, ttl = TTL_START, hop = HOP_UNK, prev = 0;
  uint8_t cat = K_BRAK, hr = NONE, resp = NONE, spo2 = NONE, ekg = E_BRAK, ruch = 0, bat = NONE;   // DATA/ALARM
  bool gps = false; uint8_t gpsSrc = 0; int32_t lat = 0, lon = 0;   // pozycja (1e-5 stopnia); gpsSrc: 0 ustalona, 1 ustalona + korekta z GPS
  bool reag = false;                // pacjent nacisnal OK (reaguje) w ostatnich 10 min
  bool sosOdw = false;              // pacjent odwolal SOS przyciskiem OK
  uint16_t nast = 0;                // DATA/ALARM/BEACON: za ile s nadawca nada znowu (0 = nie wiadomo)
  bool pilny = false;               // BEACON: nadany dluga preambula (resynchronizacja), przekazac tez dluga
  uint32_t cel = 0;                 // (nie wysylane) chwila nastepnego nadania; txPkt liczy z niej nast tuz przed nadaniem
  uint8_t ackSrc = 0, ackSeq = 0;   // ACK
  uint8_t cmd = 0, dst = 0;         // CMD (dst 0 = wszyscy)
};

// ---- strumien bitow (MSB first) ----
struct BitW {
  uint8_t *b; uint16_t cap; uint16_t n; bool ok;
  void init(uint8_t *buf, uint16_t c);
  void put(uint32_t v, uint8_t bits);
  uint8_t bytes() const;
};
struct BitR {
  const uint8_t *b; uint16_t nbits; uint16_t n; bool ok;
  void init(const uint8_t *buf, uint8_t len);
  uint32_t get(uint8_t bits);
  bool jeden();
};
struct SeenE { uint8_t src, seq; };
struct Okno { bool uzyte; uint8_t prev, src; uint32_t tExp, zapas; };   // oczekiwany pakiet (budzik)

volatile bool rxFlag = false;
bool rxArmed = false;                  // tryb demo: radio juz w trybie odbioru
bool radioOK = false;
SeenE seenTab[32]; uint8_t seenPos = 0;
Okno okna[16];
uint32_t ostatniCAD = 0, ostatniKrokOkna = 0;
uint32_t txBytes = 0, txPkts = 0, txRawBytes = 0;   // statystyka zuzycia sieci (v2 vs format v1)

// =====================  koniec typow, ponizej tylko funkcje  =====================
// ---- strumien bitow: implementacja ----
void BitW::init(uint8_t *buf, uint16_t c) { b = buf; cap = c; n = 0; ok = true; memset(buf, 0, c); }
void BitW::put(uint32_t v, uint8_t bits) {
  for (int i = bits - 1; i >= 0; i--) {
    if (n >= cap * 8u) { ok = false; return; }
    if ((v >> i) & 1) b[n >> 3] |= (uint8_t)(0x80 >> (n & 7));
    n++;
  }
}
uint8_t BitW::bytes() const { return (uint8_t)((n + 7) / 8); }
void BitR::init(const uint8_t *buf, uint8_t len) { b = buf; nbits = (uint16_t)len * 8; n = 0; ok = true; }
uint32_t BitR::get(uint8_t bits) {
  uint32_t v = 0;
  for (uint8_t i = 0; i < bits; i++) {
    if (n >= nbits) { ok = false; return 0; }
    v = (v << 1) | ((b[n >> 3] >> (7 - (n & 7))) & 1);
    n++;
  }
  return v;
}
bool BitR::jeden() { return get(1) != 0; }

// ---- kody pol ----
// typ:      DANE 0 | ACK 10 | ALARM 110 | BEACON 1110 | CMD 1111
void putType(BitW &w, uint8_t t) {
  switch (t) { case T_DATA: w.put(0, 1); break; case T_ACK: w.put(2, 2); break;
               case T_ALARM: w.put(6, 3); break; case T_BEACON: w.put(14, 4); break; default: w.put(15, 4); }
}
uint8_t getType(BitR &r) {
  if (!r.jeden()) return T_DATA; if (!r.jeden()) return T_ACK; if (!r.jeden()) return T_ALARM;
  return r.jeden() ? T_CMD : T_BEACON;
}
// id wezla: 0..15 -> 0+4 bity | inne -> 1+8 bitow
void putId(BitW &w, uint8_t v) { if (v < 16) { w.put(0, 1); w.put(v, 4); } else { w.put(1, 1); w.put(v, 8); } }
uint8_t getId(BitR &r) { return r.jeden() ? (uint8_t)r.get(8) : (uint8_t)r.get(4); }
// kategoria: Z 0 | Y 10 | R 110 | BRAK 1110 | CZARNY 11110 | SOS 11111
void putCat(BitW &w, uint8_t c) {
  switch (c) { case K_ZIELONY: w.put(0, 1); break; case K_ZOLTY: w.put(2, 2); break;
               case K_CZERWONY: w.put(6, 3); break; case K_CZARNY: w.put(30, 5); break; case K_SOS: w.put(31, 5); break;
               default: w.put(14, 4); }
}
uint8_t getCat(BitR &r) {
  if (!r.jeden()) return K_ZIELONY; if (!r.jeden()) return K_ZOLTY; if (!r.jeden()) return K_CZERWONY;
  if (!r.jeden()) return K_BRAK;
  return r.jeden() ? K_SOS : K_CZARNY;
}
// tetno: 40..103 -> 1+6 | brak -> 00 | inne -> 01+8
void putHr(BitW &w, uint8_t v) {
  if (v == NONE) w.put(0, 2);
  else if (v >= 40 && v <= 103) { w.put(1, 1); w.put(v - 40, 6); }
  else { w.put(1, 2); w.put(v, 8); }
}
uint8_t getHr(BitR &r) {
  if (r.jeden()) return (uint8_t)(40 + r.get(6));
  return r.jeden() ? (uint8_t)r.get(8) : NONE;
}
// oddechy/min: 10..25 -> 1+4 | 0..63 -> 01+6 | inne -> 001+8 | brak -> 000
void putResp(BitW &w, uint8_t v) {
  if (v == NONE) w.put(0, 3);
  else if (v >= 10 && v <= 25) { w.put(1, 1); w.put(v - 10, 4); }
  else if (v <= 63) { w.put(1, 2); w.put(v, 6); }
  else { w.put(1, 3); w.put(v, 8); }
}
uint8_t getResp(BitR &r) {
  if (r.jeden()) return (uint8_t)(10 + r.get(4));
  if (r.jeden()) return (uint8_t)r.get(6);
  return r.jeden() ? (uint8_t)r.get(8) : NONE;
}
// SpO2: brak -> 0 | 1+8
void putSpo2(BitW &w, uint8_t v) { if (v == NONE) w.put(0, 1); else { w.put(1, 1); w.put(v, 8); } }
uint8_t getSpo2(BitR &r) { return r.jeden() ? (uint8_t)r.get(8) : NONE; }
// EKG: OK 1 | NIE 01 | BRAK 001 | KALIB 000
void putEkg(BitW &w, uint8_t e) {
  switch (e) { case E_OK: w.put(1, 1); break; case E_NIE: w.put(1, 2); break; case E_BRAK: w.put(1, 3); break; default: w.put(0, 3); }
}
uint8_t getEkg(BitR &r) { if (r.jeden()) return E_OK; if (r.jeden()) return E_NIE; return r.jeden() ? E_BRAK : E_KALIB; }
// ruch: 0..15 -> 0+4 | 1+8
void putRuch(BitW &w, uint8_t v) { if (v < 16) { w.put(0, 1); w.put(v, 4); } else { w.put(1, 1); w.put(v, 8); } }
uint8_t getRuch(BitR &r) { return r.jeden() ? (uint8_t)r.get(8) : (uint8_t)r.get(4); }
// bateria %: brak -> 1 | 0+8
void putBat(BitW &w, uint8_t v) { if (v == NONE) w.put(1, 1); else { w.put(0, 1); w.put(v, 8); } }
uint8_t getBat(BitR &r) { return r.jeden() ? NONE : (uint8_t)r.get(8); }
// pozycja: brak -> 0 | 1 + zrodlo(1) + szer. 25 bitow ze znakiem + dl. 26 bitow ze znakiem (1e-5 stopnia)
void putGps(BitW &w, bool jest, uint8_t src, int32_t lat, int32_t lon) {
  if (!jest) { w.put(0, 1); return; }
  w.put(1, 1); w.put(src & 1, 1); w.put((uint32_t)lat & 0x1FFFFFF, 25); w.put((uint32_t)lon & 0x3FFFFFF, 26);
}
// nast: brak -> 0 | 1 + 11 bitow (sekundy, max 2047)
void putNast(BitW &w, uint16_t s) { if (!s) { w.put(0, 1); return; } w.put(1, 1); w.put(s > 2047 ? 2047 : s, 11); }
uint16_t getNast(BitR &r) { return r.jeden() ? (uint16_t)r.get(11) : 0; }
int32_t zeZnakiem(uint32_t v, uint8_t bity) { return (v & (1UL << (bity - 1))) ? (int32_t)(v | ~((1UL << bity) - 1)) : (int32_t)v; }

// ---- caly pakiet ----
uint8_t encode(const Pkt &p, uint8_t *out, uint8_t cap) {
  BitW w; w.init(out, cap);
  putType(w, p.type);
  putId(w, p.src);
  if (p.type == T_ACK) {
    putId(w, p.ackSrc); w.put(p.ackSeq & 0x7F, 7);
  } else {
    w.put(p.seq & 0x7F, 7);
    w.put(p.ttl > 7 ? 7 : p.ttl, 3);
    w.put(p.hop > HOP_UNK ? HOP_UNK : p.hop, 3);
    putId(w, p.prev);
    if (p.type == T_DATA || p.type == T_ALARM) {
      putCat(w, p.cat); putHr(w, p.hr); putResp(w, p.resp); putEkg(w, p.ekg);
      putRuch(w, p.ruch); putSpo2(w, p.spo2); putBat(w, p.bat);
      putGps(w, p.gps, p.gpsSrc, p.lat, p.lon); w.put(p.reag ? 1 : 0, 1); w.put(p.sosOdw ? 1 : 0, 1);
      putNast(w, p.nast);
    } else if (p.type == T_BEACON) {
      putNast(w, p.nast); w.put(p.pilny ? 1 : 0, 1);
    } else if (p.type == T_CMD) {
      putId(w, p.dst); w.put(p.cmd & 0x0F, 4);
    }
  }
  return w.ok ? w.bytes() : 0;
}
bool decode(const uint8_t *in, uint8_t len, Pkt &p) {
  if (len == 0) return false;
  BitR r; r.init(in, len);
  p = Pkt();
  p.type = getType(r);
  p.src = getId(r);
  if (p.type == T_ACK) {
    p.ackSrc = getId(r); p.ackSeq = (uint8_t)r.get(7);
  } else {
    p.seq = (uint8_t)r.get(7); p.ttl = (uint8_t)r.get(3); p.hop = (uint8_t)r.get(3); p.prev = getId(r);
    if (p.type == T_DATA || p.type == T_ALARM) {
      p.cat = getCat(r); p.hr = getHr(r); p.resp = getResp(r); p.ekg = getEkg(r);
      p.ruch = getRuch(r); p.spo2 = getSpo2(r); p.bat = getBat(r);
      p.gps = r.jeden();
      if (p.gps) { p.gpsSrc = (uint8_t)r.get(1); p.lat = zeZnakiem(r.get(25), 25); p.lon = zeZnakiem(r.get(26), 26); }
      p.reag = r.jeden();
      p.sosOdw = r.jeden();
      p.nast = getNast(r);
    } else if (p.type == T_BEACON) {
      p.nast = getNast(r); p.pilny = r.jeden();
    } else if (p.type == T_CMD) {
      p.dst = getId(r); p.cmd = (uint8_t)r.get(4);
    }
  }
  return r.ok;
}


// =====================================================================
// ===  Warstwa radiowa v2 (wymaga globalnego obiektu `radio` i stalych
// ===  MY_ID, ALLOWED[], ENFORCE_TOPOLOGY zdefiniowanych w szkicu)
// =====================================================================

void IRAM_ATTR onRx() { rxFlag = true; }

bool radioStart() {
  int st = radio.begin(FREQ_MHZ, BW_KHZ, SF, CR, SYNC_WORD, TX_DBM, PRE_SHORT, 0);
  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("[RADIO] Blad radia: %d. Sprawdz okablowanie LoRa i zasilanie 3,3 V.\n", st);
    return false;
  }
  radio.setCRC(true);
  radio.setPreambleLength(PRE_RX);
  radio.setPacketReceivedAction(onRx);
  radio.sleep();
  radioOK = true;
  return true;
}

bool allowedFrom(uint8_t id) {
  if (!ENFORCE_TOPOLOGY) return true;
  for (uint8_t a : ALLOWED) if (a == id) return true;
  return false;
}

// deduplikacja (src, seq)
bool wasSeen(uint8_t s, uint8_t q) { for (auto &e : seenTab) if (e.src == s && e.seq == q) return true; return false; }
void markSeen(uint8_t s, uint8_t q) { seenTab[seenPos++ & 31] = {s, q}; }


// Wysyla pakiet z preambula `pre` (PRE_SHORT: ACK, PRE_SCHED: planowy, PRE_LONG: pilny).
bool txPkt(const Pkt &p, uint16_t pre) {
  bool longPre = pre > PRE_SHORT;
  if (!radioOK) return false;
  radio.setPreambleLength(pre);
  if (longPre) {                                   // krotki nasluch przed dlugim nadaniem
    for (int i = 0; i < 3; i++) {
      int c = radio.scanChannel();
      if (c != RADIOLIB_LORA_DETECTED) break;
      delay(random(200, 1500));                    // ktos nadaje: odczekaj
    }
  }
  Pkt q = p;
  if (q.cel) {                                     // budzik liczony na chwile, gdy odbiorca dostanie pakiet
    int32_t d = (int32_t)(q.cel - millis()) - (int32_t)(pre * 1.024f) - 60;
    q.nast = d > 1000 ? (uint16_t)((d + 500) / 1000) : 0;
  }
  uint8_t buf[24];
  uint8_t n = encode(q, buf, sizeof(buf));
  if (n == 0) return false;
  int st = radio.transmit(buf, n);
  radio.setPreambleLength(PRE_RX);               // z powrotem do odbioru dowolnej preambuly
  rxFlag = false; rxArmed = false;
  txBytes += n; txPkts++;
  txRawBytes += (p.type == T_ACK) ? 9 : (p.type == T_DATA || p.type == T_ALARM) ? (p.gps ? 24 : 15) : (p.type == T_BEACON ? 11 : 7);  // ile zajmowalby format v1
  return st == RADIOLIB_ERR_NONE;
}

// Odbior jednego pakietu w ciagu timeoutMs (radio w trybie RX).
bool rxWait(Pkt &p, uint32_t timeoutMs, float *rssi) {
  if (!radioOK) return false;
  rxFlag = false; rxArmed = false;
  radio.setPreambleLength(PRE_RX);
  radio.startReceive();
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (rxFlag) {
      rxFlag = false;
      uint8_t buf[32];
      size_t len = radio.getPacketLength();
      int st = radio.readData(buf, len > sizeof(buf) ? sizeof(buf) : len);
      if (rssi) *rssi = radio.getRSSI();
      if (st == RADIOLIB_ERR_NONE && len <= sizeof(buf) && decode(buf, (uint8_t)len, p)) {
        radio.standby();
        return true;
      }
      Serial.printf("[RX] odrzucony pakiet: odczyt=%d dlugosc=%u\n", st, (unsigned)len);
      radio.startReceive();
    }
    delay(1);
  }
  radio.standby();
  return false;
}

// Czeka na ACK dla (src, seq) od dozwolonego wezla.
bool waitAck(uint8_t src, uint8_t seq, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    Pkt a; float r;
    if (!rxWait(a, timeoutMs - (millis() - t0), &r)) return false;
    if (a.type == T_ACK && a.ackSrc == src && a.ackSeq == (seq & 0x7F) && allowedFrom(a.src)) return true;
  }
  return false;
}

void sendAck(const Pkt &p) {
  Pkt a; a.type = T_ACK; a.src = MY_ID; a.ackSrc = p.src; a.ackSeq = p.seq & 0x7F;
  delay(random(2, 25));                            // rozrzut, gdy kilka wezlow potwierdza
  txPkt(a, PRE_SHORT);
}

// ---- budzik w pakiecie: okna oczekiwania na zapowiedziane pakiety ----
uint32_t umin(uint32_t a, uint32_t b) { return a < b ? a : b; }
uint32_t zapasDla(uint32_t ms) { return ms * 3 / 100 + 1500; }   // dryf zegara RC w uspieniu + opoznienia
void oknoUstaw(uint8_t prev, uint8_t src, uint16_t nastS) {
  int wolne = -1;
  for (int i = 0; i < 16; i++) {
    if (okna[i].uzyte && okna[i].prev == prev && okna[i].src == src) { wolne = i; break; }
    if (!okna[i].uzyte && wolne < 0) wolne = i;
  }
  if (wolne < 0) return;
  if (!nastS) { okna[wolne].uzyte = false; return; }
  uint32_t ms = (uint32_t)nastS * 1000;
  okna[wolne] = {true, prev, src, millis() + ms, zapasDla(ms)};
}
void oknaSprzataj() {                               // okno minelo bez pakietu: nadawca przejdzie na tryb pilny
  for (auto &o : okna) if (o.uzyte && (int32_t)(millis() - (o.tExp + o.zapas)) > 0) o.uzyte = false;
}
bool wOknie() {
  for (auto &o : okna) if (o.uzyte && (int32_t)(millis() - (o.tExp - o.zapas)) >= 0 && (int32_t)(millis() - (o.tExp + o.zapas)) <= 0) return true;
  return false;
}
int32_t doOkna() {                                  // ms do poczatku najblizszego okna (0 = trwa), duzo = brak
  int32_t m = 0x3FFFFFFF;
  for (auto &o : okna) if (o.uzyte) { int32_t d = (int32_t)((o.tExp - o.zapas) - millis()); if (d < m) m = d; }
  return m < 0 ? 0 : m;
}
bool oknoTrwa(uint8_t prev, uint8_t src) {         // czy ten pakiet przyszedl w zapowiedzianym oknie
  for (auto &o : okna) if (o.uzyte && o.prev == prev && o.src == src &&
                           (int32_t)(millis() - (o.tExp - o.zapas)) >= 0 && (int32_t)(millis() - (o.tExp + o.zapas)) <= 0) return true;
  return false;
}
bool blisko(uint32_t t, uint32_t okresMs) {          // czy teraz jest blisko zapowiedzianego czasu t
  int32_t d = (int32_t)(millis() - t);
  return (uint32_t)(d < 0 ? -d : d) < zapasDla(okresMs) / 2;
}
bool nasluchTeraz() {                               // czy teraz zrobic CAD
  if (millis() - ostatniCAD >= LPL_MS) return true;
  return wOknie() && millis() - ostatniKrokOkna >= KROK_OKNA_MS;
}
uint32_t doNasluchu() {                             // ms do nastepnego CAD
  uint32_t a = LPL_MS - umin(LPL_MS, millis() - ostatniCAD);
  if (wOknie()) { uint32_t b = KROK_OKNA_MS - umin(KROK_OKNA_MS, millis() - ostatniKrokOkna); if (b < a) a = b; }
  else { int32_t d = doOkna(); if ((uint32_t)d < a) a = (uint32_t)d; }
  return a;
}

// Nasluch okresowy (LPL): jeden CAD; gdy jest preambula, odbierz pakiet.
bool lplPoll(Pkt &p, float *rssi) {
  if (!radioOK) return false;
  if (millis() - ostatniCAD >= LPL_MS) ostatniCAD = millis();
  ostatniKrokOkna = millis();
  int c = radio.scanChannel();
  rxFlag = false;
  Serial.printf("[CAD] %s (kod %d)\n", c == RADIOLIB_LORA_DETECTED ? "WYKRYTO preambule" : "cisza", c);
  if (c != RADIOLIB_LORA_DETECTED) { radio.sleep(); return false; }
  bool ok = rxWait(p, (uint32_t)(PRE_LONG * 1.024f) + 250, rssi);
  Serial.printf("[CAD] odbior po wykryciu: %s\n", ok ? "POMYSLNY" : "brak/zly pakiet");
  radio.sleep();
  return ok;
}


// ====================================
// KONFIGURACJA
// ====================================

MAX30105 sensor;
float ruchEMA = 0;          // poziom ruchu (g), liczony z akcelerometru podczas pomiaru

const int PRZYCISK = 27;
const byte IMU = 0x68;

const unsigned long OKNO = 10000;
const unsigned long KALIBRACJA = 20000;

bool pulsOK = false;
bool imuOK = false;
bool bmi160 = false;
bool aktywnyPomiar = false;

unsigned long czasStartu = 0;
unsigned long czasWyswietlenia = 0;


// ====================================
// ZMIENNE PRZYCISKU
// ====================================

bool stanPrzycisku = HIGH;
bool poprzedniOdczyt = HIGH;

unsigned long czasZmiany = 0;


// ====================================
// ZMIENNE PULSOMETRU
// ====================================

float BPM = 0;

const int LICZBA_POMIAROW = 5;
const float ALPHA = 0.25;

unsigned long interwaly[LICZBA_POMIAROW];

int indeksPulsu = 0;
int liczbaPomiarow = 0;

unsigned long lastBeat = 0;
unsigned long lastValidBeat = 0;
unsigned long czasKontaktu = 0;
unsigned long czasOdczytuPulsu = 0;
unsigned long ostatniaProbkaPulsu = 0;

bool palec = false;

const long PROG_PALCA = 50000;


// ====================================
// ZMIENNE ODDECHU
// ====================================

int oddechy10s = 0;
int oddechyNaMinute = 0;

unsigned long historiaOddechow[16];
bool zapisanyOddech[16];

int indeksOddechu = 0;

unsigned long czasProbki = 0;
unsigned long czasOkna = 0;
unsigned long ostatniOddech = 0;

float baza[6] = {};
float filtr[6] = {};

int os = 0;
float threshold = 0;

bool pierwszaProbka = true;
bool skalibrowano = false;
bool bladKalibracji = false;
bool dolnyProg = false;
bool wynikOddechu = false;

// Bufor danych do kalibracji

const int MAX_PROBEK = 500;

float probkiKalibracji[6][MAX_PROBEK];
int liczbaProbek = 0;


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

void wyswietlSpO2() {
  Serial.print(" | SpO2: ");
  if (spo2Wynik == 255) Serial.print("--");
  else { Serial.print(spo2Wynik); Serial.print("%"); }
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
    if (!aktywnyPomiar) {                   // poza pomiarem: odpoczynek (i brak nadrabiania po light sleep)
      vTaskDelay(pdMS_TO_TICKS(50));
      t = xTaskGetTickCount();
      continue;
    }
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
// WYSWIETLANIE EKG
// ====================================

void wyswietlEKG() {

  Serial.print(" | EKG: ");

  if (!ekgKontakt)
    Serial.print("--");
  else
    Serial.print(wartoscEKG);

  if (bpmEKG > 0 && poprawneRR >= 3) { Serial.print(" ("); Serial.print((int)(bpmEKG + 0.5f)); Serial.print(" BPM)"); }

  Serial.print(" | ");
  Serial.println(statusEKG());
}


// ====================================
// KOMUNIKACJA I2C
// AKCELEROMETR: GPIO18 i GPIO19
// ====================================

uint8_t imuBledy = 0;   // kolejne nieudane odczyty akcelerometru (nadzor I2C)

void zapiszRejestr(byte reg, byte wartosc) {

  Wire1.beginTransmission(IMU);
  Wire1.write(reg);
  Wire1.write(wartosc);
  Wire1.endTransmission();
}


bool odczytajRejestry(byte reg, byte *bufor, byte n) {

  Wire1.beginTransmission(IMU);
  Wire1.write(reg);

  if (Wire1.endTransmission(false) != 0) {

    if (imuBledy < 255) imuBledy++;
    return false;
  }

  if (Wire1.requestFrom(IMU, n) != n) {

    if (imuBledy < 255) imuBledy++;
    return false;
  }

  for (int i = 0; i < n; i++)
    bufor[i] = Wire1.read();

  imuBledy = 0;

  return true;
}


// ====================================
// INICJALIZACJA AKCELEROMETRU
// ====================================

bool inicjalizacjaIMU() {

  byte id;

  // BMI160

  if (odczytajRejestry(0x00, &id, 1)
      && id == 0xD1) {

    bmi160 = true;

    zapiszRejestr(0x7E, 0x11);
    delay(100);

    zapiszRejestr(0x7E, 0x15);
    delay(100);

    zapiszRejestr(0x41, 0x03);
    zapiszRejestr(0x43, 0x00);

    return true;
  }

  // MPU6050

  if (odczytajRejestry(0x75, &id, 1)
      && id == 0x68) {

    bmi160 = false;

    zapiszRejestr(0x6B, 0x00);
    zapiszRejestr(0x1B, 0x18);
    zapiszRejestr(0x1C, 0x00);

    return true;
  }

  return false;
}


// ====================================
// ODCZYT AKCELEROMETRU I ZYROSKOPU
// ====================================

bool odczytajIMU(float *dane) {

  byte b[14];

  if (bmi160) {

    if (!odczytajRejestry(0x0C, b, 12))
      return false;

    for (int i = 0; i < 3; i++) {

      int16_t gyro =
        (int16_t)((b[2*i+1] << 8) | b[2*i]);

      int16_t acc =
        (int16_t)((b[7+2*i] << 8) | b[6+2*i]);

      dane[i] = acc / 16384.0;
      dane[i+3] = gyro / 16.4;
    }

  } else {

    if (!odczytajRejestry(0x3B, b, 14))
      return false;

    for (int i = 0; i < 3; i++) {

      int16_t acc =
        (int16_t)((b[2*i] << 8) | b[2*i+1]);

      int16_t gyro =
        (int16_t)((b[8+2*i] << 8) | b[9+2*i]);

      dane[i] = acc / 16384.0;
      dane[i+3] = gyro / 16.4;
    }
  }

  return true;
}


// ====================================
// RESET PULSOMETRU
// ====================================

void resetPulsu() {

  BPM = 0;

  lastBeat = 0;
  lastValidBeat = 0;

  indeksPulsu = 0;
  liczbaPomiarow = 0;

  for (int i = 0; i < LICZBA_POMIAROW; i++)
    interwaly[i] = 0;
}


// ====================================
// MEDIANA INTERWALOW
// ====================================

float medianaInterwalow() {

  unsigned long tab[LICZBA_POMIAROW];

  for (int i = 0; i < liczbaPomiarow; i++)
    tab[i] = interwaly[i];

  for (int i = 0; i < liczbaPomiarow - 1; i++) {

    for (int j = i + 1; j < liczbaPomiarow; j++) {

      if (tab[i] > tab[j]) {

        unsigned long temp = tab[i];
        tab[i] = tab[j];
        tab[j] = temp;
      }
    }
  }

  if (liczbaPomiarow == 0)
    return 0;

  if (liczbaPomiarow % 2 == 0) {

    return (tab[liczbaPomiarow / 2 - 1]
          + tab[liczbaPomiarow / 2]) / 2.0;
  }

  return tab[liczbaPomiarow / 2];
}


// ====================================
// FILTROWANIE PULSU
// ====================================

void filtrujPuls(unsigned long interwal) {

  interwaly[indeksPulsu] = interwal;

  indeksPulsu =
    (indeksPulsu + 1) % LICZBA_POMIAROW;

  if (liczbaPomiarow < LICZBA_POMIAROW)
    liczbaPomiarow++;

  if (liczbaPomiarow < 3)
    return;

  float mediana = medianaInterwalow();

  int zgodne = 0;

  for (int i = 0; i < liczbaPomiarow; i++) {

    if (fabs(interwaly[i] - mediana)
        <= 0.25 * mediana) {

      zgodne++;
    }
  }

  if (zgodne < 3)
    return;

  float nowyBPM = 60000.0 / mediana;

  // Filtr EMA

  if (BPM == 0)
    BPM = nowyBPM;

  else
    BPM = (1.0 - ALPHA) * BPM
        + ALPHA * nowyBPM;

  lastValidBeat = millis();
}


// ====================================
// PRZETWARZANIE PROBKI PULSU
// ====================================

void przetworzPuls(long IR, unsigned long teraz) {

  if (IR < PROG_PALCA || IR >= 260000) {

    resetPulsu();
    palec = false;

    return;
  }

  if (!palec) {

    resetPulsu();

    palec = true;
    czasKontaktu = teraz;
  }

  bool uderzenie = checkForBeat(IR);

  // Stabilizacja po przylozeniu palca

  if (teraz - czasKontaktu < 2000)
    return;

  if (!uderzenie)
    return;

  if (lastBeat == 0) {

    lastBeat = teraz;
    return;
  }

  unsigned long interwal = teraz - lastBeat;

  // Odrzucenie zbyt krotkiego interwalu

  if (interwal < 270)
    return;

  lastBeat = teraz;

  if (interwal > 2000) {

    resetPulsu();
    lastBeat = teraz;

    return;
  }

  filtrujPuls(interwal);
}


// ====================================
// POMIAR PULSU
// ====================================

void pomiarPulsu() {

  if (!pulsOK)
    return;

  unsigned long teraz = millis();

  if (teraz - czasOdczytuPulsu < 4)
    return;

  czasOdczytuPulsu = teraz;

  if (BPM > 0 && teraz - lastValidBeat > 4000)
    resetPulsu();

  if (teraz - ostatniaProbkaPulsu > 500) {

    resetPulsu();
    palec = false;
  }

  uint16_t noweProbki = sensor.check();

  if (noweProbki == 0)
    return;

  ostatniaProbkaPulsu = millis();

  // Zabezpieczenie przed przepelnieniem
  // bufora biblioteki

  if (noweProbki >= 4) {

    while (sensor.available())
      sensor.nextSample();

    resetPulsu();
    palec = false;

    return;
  }

  int liczba = sensor.available();

  unsigned long czasOstatniej = millis();

  while (sensor.available()) {

    long IR = sensor.getFIFOIR();

    spo2Probka(sensor.getFIFORed(), IR);   // SpO2 (dodane)

    unsigned long czasTejProbki =
      czasOstatniej - (liczba - 1) * 10UL;

    sensor.nextSample();

    przetworzPuls(IR, czasTejProbki);

    liczba--;
  }
}


// ====================================
// RESET POMIARU ODDECHU
// ====================================

void resetOddechow() {

  for (int i = 0; i < 16; i++) {

    historiaOddechow[i] = 0;
    zapisanyOddech[i] = false;
  }

  indeksOddechu = 0;

  oddechy10s = 0;
  oddechyNaMinute = 0;

  ostatniOddech = 0;

  dolnyProg = false;
  wynikOddechu = false;
}


// ====================================
// ZAPIS WYKRYTEGO ODDECHU
// ====================================

void zapiszOddech(unsigned long teraz) {

  historiaOddechow[indeksOddechu] = teraz;

  zapisanyOddech[indeksOddechu] = true;

  indeksOddechu = (indeksOddechu + 1) % 16;

  ostatniOddech = teraz;
}


// ====================================
// RUCHOME OKNO 10 SEKUND
// ====================================

void aktualizujOddechy() {

  unsigned long teraz = millis();

  int licznik = 0;

  for (int i = 0; i < 16; i++) {

    if (zapisanyOddech[i]) {

      if (teraz - historiaOddechow[i] < OKNO) {

        licznik++;

      } else {

        zapisanyOddech[i] = false;
      }
    }
  }

  oddechy10s = licznik;
  oddechyNaMinute = licznik * 6;
}


// ====================================
// ANALIZA OSI PODCZAS KALIBRACJI
// ====================================

float ocenOs(int nrOsi, float &prog) {

  float sumaKwadratow = 0;

  for (int i = 0; i < liczbaProbek; i++) {

    float x = probkiKalibracji[nrOsi][i];

    sumaKwadratow += x * x;
  }

  // RMS - amplituda sygnalu

  float rms =
    sqrt(sumaKwadratow / liczbaProbek);

  float minProg =
    (nrOsi < 3) ? 0.0007 : 0.05;

  if (rms < minProg)
    return -1;

  // Indywidualny prog dla kazdej osi

  prog = 0.35 * rms;

  if (prog < minProg)
    prog = minProg;

  bool dol = false;

  int poprzedniCykl = -1;
  int cykle = 0;
  int liczbaInterwalow = 0;

  float suma = 0;
  float suma2 = 0;

  // Sprawdzanie powtarzalnosci oddechu

  for (int i = 0; i < liczbaProbek; i++) {

    float x = probkiKalibracji[nrOsi][i];

    if (x < -prog)
      dol = true;

    if (dol && x > prog) {

      // Minimum 0,92 s miedzy cyklami

      if (poprzedniCykl < 0
          || i - poprzedniCykl >= 23) {

        if (poprzedniCykl >= 0) {

          float dt =
            (i - poprzedniCykl) * 0.04;

          suma += dt;
          suma2 += dt * dt;

          liczbaInterwalow++;
        }

        poprzedniCykl = i;
        cykle++;
      }

      dol = false;
    }
  }

  if (cykle < 2)
    return -1;

  float srednia = suma / liczbaInterwalow;

  float wariancja =
    suma2 / liczbaInterwalow
    - srednia * srednia;

  if (wariancja < 0)
    wariancja = 0;

  float odchylenie = sqrt(wariancja);

  float regularnosc =
    1.0 / (1.0 + odchylenie / srednia);

  float amplituda = rms / minProg;

  if (amplituda > 5)
    amplituda = 5;

  float pewnosc = (cykle >= 3) ? 1.0 : 0.5;

  return amplituda * regularnosc * pewnosc;
}


// ====================================
// ZAKONCZENIE KALIBRACJI
// ====================================

void zakonczKalibracje() {

  if (liczbaProbek < 250) {

    bladKalibracji = true;
    return;
  }

  float najlepszyWynik = -1;

  for (int i = 0; i < 6; i++) {

    float prog = 0;

    float wynik = ocenOs(i, prog);

    if (wynik > najlepszyWynik) {

      najlepszyWynik = wynik;

      os = i;
      threshold = prog;
    }
  }

  if (najlepszyWynik < 0) {

    bladKalibracji = true;

    Serial.println(
      "Nie wykryto wzorca oddechu."
    );

    Serial.println(
      "Popraw czujnik i nacisnij START."
    );

    return;
  }

  skalibrowano = true;

  resetOddechow();

  czasOkna = millis();

  Serial.println("Kalibracja zakonczona!");

  Serial.print("Wybrana os: ");
  Serial.println(os);

  Serial.print("Prog oddechu: ");
  Serial.println(threshold, 6);
}


// ====================================
// POMIAR ODDECHU
// ====================================

void pomiarOddechu() {

  if (!imuOK || bladKalibracji)
    return;

  unsigned long teraz = millis();

  // Probkowanie 25 Hz

  if (teraz - czasProbki < 40)
    return;

  czasProbki = teraz;

  float dane[6];

  if (!odczytajIMU(dane)) {

    resetOddechow();

    if (skalibrowano)
      czasOkna = teraz;

    return;
  }

  // Pierwsza probka

  if (pierwszaProbka) {

    for (int i = 0; i < 6; i++) {

      baza[i] = dane[i];
      filtr[i] = 0;
    }

    pierwszaProbka = false;
  }

  // Usuniecie skladowej stalej
  // oraz filtrowanie szumu

  for (int i = 0; i < 6; i++) {

    baza[i] = 0.98 * baza[i]
            + 0.02 * dane[i];

    float sygnal = dane[i] - baza[i];

    filtr[i] = 0.8 * filtr[i]
             + 0.2 * sygnal;
  }

  // Poziom ruchu: modul przefiltrowanego sygnalu z trzech osi akcelerometru
  ruchEMA = 0.9f * ruchEMA
          + 0.1f * sqrtf(filtr[0]*filtr[0] + filtr[1]*filtr[1] + filtr[2]*filtr[2]);

  // ================================
  // KALIBRACJA
  // ================================

  if (!skalibrowano) {

    unsigned long uplynelo =
      teraz - czasStartu;

    // Pierwsze 3 sekundy na stabilizacje

    if (uplynelo < 3000)
      return;

    // Zapisywanie przebiegu oddechu
    // ze wszystkich 6 osi

    if (liczbaProbek < MAX_PROBEK) {

      for (int i = 0; i < 6; i++) {

        probkiKalibracji[i][liczbaProbek] =
          filtr[i];
      }

      liczbaProbek++;
    }

    if (uplynelo >= KALIBRACJA)
      zakonczKalibracje();

    return;
  }

  // Pierwsze pelne okno 10 sekund

  if (teraz - czasOkna >= OKNO)
    wynikOddechu = true;

  // ================================
  // WYKRYWANIE ODDECHU
  // ================================

  float sygnal = filtr[os];

  if (sygnal < -threshold)
    dolnyProg = true;

  if (dolnyProg && sygnal > threshold) {

    if (teraz - ostatniOddech > 900) {

      zapiszOddech(teraz);
    }

    dolnyProg = false;
  }
}


// ====================================
// ROZPOCZECIE NOWEGO POMIARU
// ====================================

void rozpocznijPomiar() {

  resetEKG();
  resetSpO2();

  // Reset poprzednich wynikow

  resetPulsu();
  resetOddechow();

  palec = false;

  pierwszaProbka = true;
  skalibrowano = false;
  bladKalibracji = false;

  liczbaProbek = 0;

  os = 0;
  threshold = 0;

  czasProbki = 0;
  czasOdczytuPulsu = 0;

  for (int i = 0; i < 6; i++) {

    baza[i] = 0;
    filtr[i] = 0;
  }

  // Uruchomienie pulsometru

  if (pulsOK) {

    sensor.shutDown();

    while (sensor.available())
      sensor.nextSample();

    sensor.clearFIFO();

    sensor.wakeUp();
  }

  czasStartu = millis();
  czasOkna = czasStartu;
  ostatniaProbkaPulsu = czasStartu;

  aktywnyPomiar = true;

  Serial.println();
  Serial.println("========================");
  Serial.println("NOWY POMIAR VITAL TAG");
  Serial.println("Oddychaj normalnie.");
  Serial.println("Nie poruszaj czujnikami.");
  Serial.println("========================");
}


// ====================================
// OBSLUGA PRZYCISKU
// ====================================

void obslugaPrzycisku() {

  bool odczyt = digitalRead(PRZYCISK);

  unsigned long teraz = millis();

  if (odczyt != poprzedniOdczyt) {

    czasZmiany = teraz;
  }

  // Eliminacja drgan stykow - debounce

  if (teraz - czasZmiany >= 40) {

    if (odczyt != stanPrzycisku) {

      stanPrzycisku = odczyt;

      if (stanPrzycisku == LOW) {

        rozpocznijPomiar();
      }
    }
  }

  poprzedniOdczyt = odczyt;
}


// ====================================
// WYSWIETLANIE WYNIKOW
// ====================================

void wyswietlWyniki() {

  unsigned long teraz = millis();

  if (teraz - czasWyswietlenia < 1000)
    return;

  czasWyswietlenia = teraz;

  // Oczekiwanie na START

  if (!aktywnyPomiar) {

    Serial.println("Nacisnij START.");

    return;
  }

  // PULS

  Serial.print("Puls: ");

  if (!pulsOK) {

    Serial.print("Brak czujnika");

  } else if (!palec) {

    Serial.print("Przyloz palec");

  } else if (BPM <= 0) {

    Serial.print("Pomiar...");

  } else {

    Serial.print(BPM, 0);
    Serial.print(" BPM");
  }

  // ODDECH

  Serial.print(" | Oddechy/min: ");

  if (!imuOK) {

    Serial.print("Brak czujnika");

  } else if (bladKalibracji) {

    Serial.print("Ponow START");

  } else if (!skalibrowano) {

    unsigned long uplynelo =
      teraz - czasStartu;

    int pozostalo = 0;

    if (uplynelo < KALIBRACJA) {

      pozostalo =
        (KALIBRACJA - uplynelo + 999) / 1000;
    }

    Serial.print("Kalibracja ");
    Serial.print(pozostalo);
    Serial.print(" s");

  } else if (!wynikOddechu) {

    Serial.print("Pomiar...");

  } else {

    Serial.print(oddechyNaMinute);
  }

  // SpO2

  wyswietlSpO2();

  // EKG

  wyswietlEKG();
}


// ====================================
// NADZOR I2C (stabilnosc)
// ====================================
// Gdy czujnik przestaje odpowiadac (luzny przewod SDA/SCL, spadek zasilania),
// kod nie zalewa monitora bledami, tylko:
//  - po kilku nieudanych odczytach oznacza czujnik jako niedostepny
//    (na ekranie "Brak czujnika", tag wysyla kategorie 3 = brak danych),
//  - co 3 s ponownie uruchamia magistrale i probuje zainicjowac czujnik,
//  - po powrocie czujnika sam wznawia pomiar.

uint8_t pulsBledy = 0;
unsigned long czasNadzoru = 0;
unsigned long czasProbyI2C = 0;

bool inicjalizacjaPulsu() {

  if (!sensor.begin(Wire, I2C_SPEED_STANDARD))
    return false;

  sensor.setup(0x1F, 4, 2, 400, 411, 4096);

  if (!aktywnyPomiar)
    sensor.shutDown();

  return true;
}

void nadzorI2C() {

  unsigned long teraz = millis();

  if (teraz - czasNadzoru >= 500) {

    czasNadzoru = teraz;

    // Pulsometr: sprawdzenie obecnosci na magistrali (adres 0x57)

    if (pulsOK) {

      Wire.beginTransmission(0x57);

      if (Wire.endTransmission() != 0) {

        if (++pulsBledy >= 3) {

          pulsOK = false;
          palec = false;
          resetPulsu();

          Serial.println("[I2C] Pulsometr: utrata lacznosci, ponawiam co 3 s");
        }

      } else {

        pulsBledy = 0;
      }
    }

    // Akcelerometr: licznik bledow odczytu z odczytajRejestry()

    if (imuOK && imuBledy >= 8) {

      imuOK = false;
      resetOddechow();
      ruchEMA = 0;

      Serial.println("[I2C] Akcelerometr: utrata lacznosci, ponawiam co 3 s");
    }
  }

  if (teraz - czasProbyI2C >= 3000) {

    czasProbyI2C = teraz;

    if (!pulsOK) {

      Wire.end();
      Wire.begin(21, 22, 100000);
      Wire.setTimeOut(15);

      if (inicjalizacjaPulsu()) {

        pulsOK = true;
        pulsBledy = 0;

        resetPulsu();
        palec = false;
        ostatniaProbkaPulsu = millis();

        Serial.println("[I2C] Pulsometr: lacznosc przywrocona");
      }
    }

    if (MA_AKCELEROMETR && !imuOK) {

      Wire1.end();
      Wire1.begin(18, 19, 100000);
      Wire1.setTimeOut(15);

      imuBledy = 0;

      if (inicjalizacjaIMU()) {

        imuOK = true;

        // Oddech liczymy od nowa (nowa kalibracja), jesli pomiar trwa

        resetOddechow();

        pierwszaProbka = true;
        skalibrowano = false;
        bladKalibracji = false;
        liczbaProbek = 0;

        czasProbki = 0;
        czasStartu = millis();
        czasOkna = czasStartu;

        Serial.println("[I2C] Akcelerometr: lacznosc przywrocona");
      }
    }
  }
}


// ====================================
// FUNKCJA GLOWNA
// ====================================

void VitalTag() {

  obslugaPrzycisku();

  if (aktywnyPomiar) {

    pomiarPulsu();

    pomiarOddechu();

    aktualizujOddechy();

    pomiarEKG();
  }

  nadzorI2C();

  wyswietlWyniki();
}


// ====================================
// SETUP
// ====================================

void setupSensors() {

  Serial.begin(115200);

  // Bez zalewania monitora bledami sterownika I2C (nadzorI2C() obsluguje utrate czujnika)
  esp_log_level_set("i2c.master", ESP_LOG_NONE);
  esp_log_level_set("i2c", ESP_LOG_NONE);

  // Przycisk START

  pinMode(PRZYCISK, INPUT_PULLUP);

  // Dwie magistrale I2C

  Wire.begin(21, 22, 100000);
  Wire1.begin(18, 19, 100000);

  Wire.setTimeOut(15);
  Wire1.setTimeOut(15);

  // Pulsometr

  pulsOK = sensor.begin(
    Wire, I2C_SPEED_STANDARD
  );

  if (pulsOK) {

    sensor.setup(
      0x1F, 4, 2, 400, 411, 4096
    );

    // Wylaczenie pomiaru do czasu START

    sensor.shutDown();

    Serial.println("Pulsometr OK");

  } else {

    Serial.println("BLAD PULSOMETRU");
  }

  // Akcelerometr (wylaczony przelacznikiem MA_AKCELEROMETR)

  imuOK = MA_AKCELEROMETR && inicjalizacjaIMU();

  if (!MA_AKCELEROMETR) {

    Serial.println("Akcelerometr wylaczony (oddech nie jest mierzony)");

  } else if (imuOK) {

    Serial.println("Akcelerometr OK");

  } else {

    Serial.println("BLAD AKCELEROMETRU");
  }

  // EKG (AD8232)

  inicjalizacjaEKG();

  Serial.println();
  Serial.println("VITAL TAG GOTOWY");
  Serial.println("Nacisnij START.");
}



// ============================================================
// ============  WEZEL v4: BUDZIK W PAKIECIE, PRZEKAZYWANIE, SEN  ====
// ============================================================
// Oszczedzanie energii (v4):
//  * Kazdy raport niesie "budzik" (pole nast): za ile sekund ten wezel nada znowu. Odbiorca
//    (przekaznik / ratownik) spi do tej chwili i budzi sie tylko w oknie +-3 % + 1,5 s (CAD co 1 s).
//    Dzieki temu raport idzie z krotka preambula 1,1 s zamiast 11 s (ok. 10x mniej energii na nadawanie).
//  * Zdarzenia nieplanowane (SOS, OK, czarny, START, komendy ratownika, zgubiona synchronizacja)
//    ida preambula PILNA 30,5 s; na nie kazdy wezel sprawdza kanal co 30 s (zamiast co 10 s).
//  * Gdy krotka proba nie dostanie ACK, wezel sam przechodzi na tryb pilny (nic nie ginie).
// Harmonogram vital-taga (CZUJNIKI = true):
//  * ZIELONY / BRAK DANYCH: raport co 10 min, ZOLTY co 5 min, CZERWONY i CZARNY co 60 s
//    (pomiar 20 s, potem sen do nastepnego raportu - nie pomiar bez przerwy).
//  * Pomiar zaczyna sie tak, zeby skonczyc sie dokladnie w zapowiedzianej chwili raportu.
//  * GPS budzony komenda UBX po kablu D23 -> RX GPS tylko na czas pozycji: co 60 min (zielony, zolty),
//    co 20 min (czerwony, czarny) i od razu przy pogorszeniu stanu. 40 s rozgrzewki + okno pomiaru.
//  * Buzzer (D25): CZARNY -> 3 piski co 15 s (az zmiana kategorii albo OK); SOS: 2 piski + 1 po potwierdzeniu;
//    pogorszenie do CZERWONEGO: 2 piski; komunikat "Ratownik w drodze": 1 pisk; start: 1 pisk (test).
//  * OK po SOS: odwolanie SOS (panel ratownika kasuje wezwanie).
//  * START (D27 -> GND), SOS (D26 -> 3V3), OK (D15 -> 3V3): jak w v3.
//  * Pozycja: ustalona pozycja budynku (POZ_LAT/POZ_LON); przy dobrym fixie GPS + przesuniecie
//    od pierwszego fixu (max 200 m). Panel pokazuje, ktory to przypadek.

const uint32_t OKRES_ZIELONY  = 10UL * 60 * 1000;
const uint32_t OKRES_ZOLTY    =  5UL * 60 * 1000;
const uint32_t OKRES_CZERWONY = 60UL * 1000;
const uint32_t OKNO_POMIARU_MS = MA_AKCELEROMETR ? KALIBRACJA + OKNO + 3000 : 20000;   // bez oddechu: puls, SpO2 i EKG w 20 s
const uint32_t PRZED_RAPORTEM_MS = OKNO_POMIARU_MS + 1500;  // start pomiaru przed zapowiedzianym raportem
const uint32_t LCD_PO_PRZYCISKU_MS = 20000;
const uint32_t OK_WAZNY_MS   = 10UL * 60 * 1000;   // po przycisku OK pacjent nie jest CZARNY przez 10 min
const uint32_t KOMUNIKAT_MS  = 60000;              // "Ratownik w drodze" na LCD
const uint32_t HOP_VALID_MS  = 95UL * 60 * 1000;   // beacon ratownika co 30 min + zapas

const int PIN_SOS = 26;
const int PIN_OK = 15;                  // dawny przycisk GLOS
const int PIN_GPS_RX = 39;              // GPS TX -> D39 (VN)
const int PIN_GPS_TX = 23;              // ESP TX -> RX modulu GPS: komendy uspienia/pobudki (bez tranzystora)
const uint32_t GPS_ROZGRZEWKA_MS = 40000;
const uint32_t GPS_CO_SPOKOJNY = 60UL * 60 * 1000;  // zielony, zolty
const uint32_t GPS_CO_PILNY    = 20UL * 60 * 1000;  // czerwony, czarny
const int PIN_BUZZER = 25;              // buzzer: + / I/O -> D25
const bool BUZZER_NISKI = false;        // true, gdy modul piszczy stanem niskim (piszczy caly czas = zmien)
const uint32_t BUZZER_HZ = 2700;
const uint32_t BUZZER_CO_MS = 15000;

// ---- pozycja pokazowa (budynek; w srodku GPS nie ma dobrego fixu) ----
const double POZ_LAT = 52.23352292542105;
const double POZ_LON = 21.039472626965864;
const double KOREKTA_MAX_M = 200;

bool uzbrojony = false;
uint8_t mySeq = 0;
uint8_t katOst = K_BRAK;
uint32_t raporty = 0, bezAck = 0;
bool ostatniAck = false;
bool lcdNaPrzycisk = false;
uint32_t czasLcdOn = 0;
bool pomiarTeraz = false;
uint32_t okT = 0;                       // millis() przycisku OK (0 = nie bylo)
uint32_t komunikatT = 0;                // millis() komunikatu ratownika (0 = brak)
uint8_t myHop = HOP_UNK;
uint32_t hopStamp = 0;
bool przerwa = false;                   // pomiar przerwany przez dlugie nadawanie
bool wPomiarze = false;
uint8_t ekgOst = E_BRAK;

// harmonogram wlasnych raportow i synchronizacja z odbiorca
bool planowany = false;                 // czy mamy harmonogram
uint32_t tRaport = 0;                   // kiedy nastepny planowy raport (millis)
bool zapowiedzOK = false;               // odbiorca zna nasz budzik (ostatni raport dostal ACK)
uint32_t tZapowiedz = 0, okresZap = 0;
// synchronizacja przekazywania: dla kazdego zrodla (id 0..15) kiedy zapowiedzielismy nastepne przekazanie
uint32_t fwdT[16], fwdOkres[16];
bool fwdOK[16];

// ostatnie zaakceptowane wyniki (do filtru i do SOS); [0] = najnowszy
uint8_t hHr[3] = {NONE, NONE, NONE}, hResp[3] = {NONE, NONE, NONE}, hSpo2[3] = {NONE, NONE, NONE};
uint32_t hT[3] = {0, 0, 0};
uint8_t hN = 0;

// GPS
bool gpsFix = false;
double gLat = 0, gLon = 0, kotwLat = 0, kotwLon = 0;
bool kotwica = false;
uint32_t gpsT = 0;
char gpsLinia[100];
uint8_t gpsDl = 0;
bool gpsWl = false;
uint32_t tPoz = 0;                      // kiedy ostatnio wyslana pozycja (0 = nigdy)
bool pogorszenie = false;               // stan sie pogorszyl -> pozycja w najblizszym raporcie
bool mamPoz = false; uint8_t ostPozSrc = 0; int32_t ostLat = 0, ostLon = 0;   // ostatnia pozycja (do SOS)

uint32_t tBuzz = 0;
uint32_t sosT = 0;                      // millis() ostatniego SOS (0 = brak aktywnego)
bool sosDoOdwolania = false;            // nastepny raport niesie "SOS odwolany"

void plog(const char *fmt, ...) {
  char b[180]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a);
  Serial.print(b);
}

void lcdUspij();
void lcdPodswietlenie(bool on);
void lcdOdswiez();
void lcdLinia(uint8_t wiersz, const char *tekst);
void lcdWlacz();

bool okAktywny() { return okT != 0 && millis() - okT < OK_WAZNY_MS; }
bool komunikatAktywny() { return komunikatT != 0 && millis() - komunikatT < KOMUNIKAT_MS; }
uint8_t powaga(uint8_t k) { return k == K_ZIELONY ? 1 : k == K_ZOLTY ? 2 : k == K_CZERWONY ? 3 : k == K_CZARNY ? 4 : 0; }

// ============================  BUZZER  ============================
void buzzerCisza() { pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, BUZZER_NISKI ? HIGH : LOW); }
void buzzerSeria(uint8_t n) {
  if (!CZUJNIKI) return;
  ledcAttach(PIN_BUZZER, BUZZER_HZ, 8);
  for (uint8_t i = 0; i < n; i++) {
    ledcWrite(PIN_BUZZER, 128); delay(150);
    ledcWrite(PIN_BUZZER, BUZZER_NISKI ? 255 : 0); delay(150);
  }
  ledcDetach(PIN_BUZZER);
  buzzerCisza();                                       // spoczynek: pin trzyma poziom "cisza" tez w uspieniu
}
void buzzerObsluz() {                                  // CZARNY: 3 piski co 15 s
  if (!CZUJNIKI || katOst != K_CZARNY) return;
  if (tBuzz == 0 || millis() - tBuzz >= BUZZER_CO_MS) { tBuzz = millis(); if (!tBuzz) tBuzz = 1; buzzerSeria(3); }
}
uint32_t doBuzzera() {
  if (!CZUJNIKI || katOst != K_CZARNY) return 0x3FFFFFFF;
  uint32_t e = millis() - tBuzz;
  return e >= BUZZER_CO_MS ? 0 : BUZZER_CO_MS - e;
}

// ============================  GPS  ============================
// u-blox M8: UBX-RXM-PMREQ = uspienie (backup), budzi go dowolny bajt na RX.
// Bez kabla D23 -> RX GPS komendy nic nie robia, a GPS po prostu dziala caly czas.
void gpsUbx(uint8_t kl, uint8_t id, const uint8_t *dane, uint16_t n) {
  uint8_t a = 0, b = 0;
  uint8_t nag[4] = {kl, id, (uint8_t)(n & 0xFF), (uint8_t)(n >> 8)};
  Serial1.write(0xB5); Serial1.write(0x62);
  for (uint8_t i = 0; i < 4; i++) { Serial1.write(nag[i]); a += nag[i]; b += a; }
  for (uint16_t i = 0; i < n; i++) { Serial1.write(dane[i]); a += dane[i]; b += a; }
  Serial1.write(a); Serial1.write(b);
  Serial1.flush();
}
void gpsZasilanie(bool on) {
  if (!CZUJNIKI || on == gpsWl) return;
  gpsWl = on;
  if (on) {
    for (uint8_t i = 0; i < 8; i++) Serial1.write(0xFF);   // pobudka (pierwsze bajty moga zginac)
    Serial1.flush();
  } else {
    // wersja 0, czas 0 = do pobudki, flagi: backup | force, pobudka: UART RX
    const uint8_t pm[16] = {0, 0, 0, 0,  0, 0, 0, 0,  0x06, 0, 0, 0,  0x08, 0, 0, 0};
    gpsUbx(0x02, 0x41, pm, sizeof(pm));
  }
  plog("[GPS] %s\n", on ? "obudzony (szukam fixu)" : "uspiony");
}
bool pozycjaNalezna() {
  if (!CZUJNIKI) return false;
  if (tPoz == 0 || pogorszenie) return true;
  uint32_t co = (katOst == K_CZERWONY || katOst == K_CZARNY) ? GPS_CO_PILNY : GPS_CO_SPOKOJNY;
  return millis() - tPoz + 90000 >= co;                // z wyprzedzeniem jednego raportu czerwonego
}

double nmeaStopnie(const char *v, const char *pol) {     // ddmm.mmmm -> stopnie
  if (!v[0]) return NAN;
  double x = atof(v);
  int st = (int)(x / 100);
  double d = st + (x - st * 100) / 60.0;
  if (pol[0] == 'S' || pol[0] == 'W') d = -d;
  return d;
}

void gpsZdanie(char *s) {
  // suma kontrolna
  char *gw = strchr(s, '*');
  if (!gw || s[0] != '$') return;
  uint8_t cs = 0;
  for (char *c = s + 1; c < gw; c++) cs ^= (uint8_t)*c;
  if (strtol(gw + 1, NULL, 16) != cs) return;
  *gw = 0;
  if (strncmp(s + 3, "GGA", 3) != 0) return;            // $GPGGA / $GNGGA
  const char *f[16]; int n = 0;
  f[n++] = s;
  for (char *c = s; *c && n < 16; c++) if (*c == ',') { *c = 0; f[n++] = c + 1; }
  if (n < 9) return;
  int jakosc = atoi(f[6]), sat = atoi(f[7]);
  float hdop = atof(f[8]);
  double la = nmeaStopnie(f[2], f[3]), lo = nmeaStopnie(f[4], f[5]);
  if (jakosc > 0 && sat >= 4 && hdop > 0 && hdop < 5 && !isnan(la) && !isnan(lo)) {
    gLat = la; gLon = lo; gpsFix = true; gpsT = millis();
  }
}

void gpsCzytaj() {
  if (!CZUJNIKI) return;
  while (Serial1.available()) {
    char c = (char)Serial1.read();
    if (c == '\r') continue;
    if (c == '\n') { gpsLinia[gpsDl] = 0; if (gpsDl > 10) gpsZdanie(gpsLinia); gpsDl = 0; continue; }
    if (gpsDl < sizeof(gpsLinia) - 1) gpsLinia[gpsDl++] = c; else gpsDl = 0;
  }
}

void pozycjaDoPakietu(Pkt &p) {
  if (!CZUJNIKI) return;
  double la = POZ_LAT, lo = POZ_LON;
  uint8_t src = 0;
  if (gpsFix && millis() - gpsT < 5UL * 60 * 1000) {
    if (!kotwica) { kotwica = true; kotwLat = gLat; kotwLon = gLon; }
    double dN = (gLat - kotwLat) * 111320.0;
    double dE = (gLon - kotwLon) * 111320.0 * cos(kotwLat * 3.14159265358979 / 180.0);
    if (sqrt(dN * dN + dE * dE) <= KOREKTA_MAX_M) { la += gLat - kotwLat; lo += gLon - kotwLon; src = 1; }
  }
  p.gps = true; p.gpsSrc = src;
  p.lat = (int32_t)lround(la * POZ_SKALA);
  p.lon = (int32_t)lround(lo * POZ_SKALA);
  mamPoz = true; ostPozSrc = src; ostLat = p.lat; ostLon = p.lon;
}

// ======================  FILTR WYNIKOW  =======================
// Tylko prawdziwe pomiary. Odrzucane sa wartosci fizjologicznie niemozliwe (artefakt czujnika),
// a nagly skok wzgledem poprzednich raportow jest sprawdzany powtornym pomiarem.
uint8_t bramkaHr(uint8_t v)   { return (v == NONE || v < 25 || v > 220) ? NONE : v; }
uint8_t bramkaResp(uint8_t v) { return (v == NONE || v > 60) ? NONE : v; }          // 0 = bezdech (prawdziwy wynik)
uint8_t bramkaSpo2(uint8_t v) { if (v == NONE || v < 70) return NONE; return v > 100 ? 100 : v; }   // <70: artefakt (SpO2 bez kalibracji)

void surowe(uint8_t &hr, uint8_t &resp, uint8_t &spo2) {
  float t = tetnoBPM();
  hr   = bramkaHr(t > 0 ? (uint8_t)min(254.0f, t + 0.5f) : NONE);
  resp = bramkaResp((imuOK && skalibrowano && wynikOddechu && !bladKalibracji) ? (uint8_t)min(254, oddechyNaMinute) : NONE);
  spo2 = bramkaSpo2(spo2Wynik);
}

bool historiaWazna() {
  uint32_t okres = (katOst == K_ZOLTY) ? OKRES_ZOLTY : OKRES_ZIELONY;
  return hN > 0 && millis() - hT[0] < 2 * okres + 120000;
}
bool skok(uint8_t a, uint8_t b, int tolAbs, int tolProc) {    // czy a odbiega od b
  if (a == NONE || b == NONE) return false;
  int d = abs((int)a - (int)b);
  return d > max(tolAbs, (int)b * tolProc / 100);
}
uint8_t mediana3(uint8_t a, uint8_t b, uint8_t c) {
  if (a == NONE) return (b == NONE) ? c : (c == NONE ? b : (uint8_t)((b + c + 1) / 2));
  if (b == NONE) return (c == NONE) ? a : (uint8_t)((a + c + 1) / 2);
  if (c == NONE) return (uint8_t)((a + b + 1) / 2);
  return max(min(a, b), min(max(a, b), c));
}
// a = pierwszy (podejrzany) pomiar, b = powtorka, p = poprzedni raport
uint8_t rozstrzygnij(uint8_t p, uint8_t a, uint8_t b, int tolAbs, int tolProc) {
  if (b == NONE) return NONE;                          // nie da sie potwierdzic -> brak
  if (!skok(a, b, tolAbs, tolProc)) return (uint8_t)((a + b + 1) / 2);   // zmiana potwierdzona
  return mediana3(p, a, b);
}
void zapiszHistorie(uint8_t hr, uint8_t resp, uint8_t spo2) {
  for (int i = 2; i > 0; i--) { hHr[i] = hHr[i - 1]; hResp[i] = hResp[i - 1]; hSpo2[i] = hSpo2[i - 1]; hT[i] = hT[i - 1]; }
  hHr[0] = hr; hResp[0] = resp; hSpo2[0] = spo2; hT[0] = millis();
  if (hN < 3) hN++;
}

// Kategoria z przefiltrowanych wartosci (progi jak w v2; CZARNY liczy kategoria() z surowych danych)
uint8_t kategoriaZ(uint8_t hr, uint8_t resp, uint8_t spo2) {
  if (hr == NONE && resp == NONE) return K_BRAK;
  uint8_t k = K_ZIELONY;
  if (hr != NONE) {
    if (hr < 40 || hr > 130) return K_CZERWONY;
    if (hr < 50 || hr > 110) k = K_ZOLTY;
  }
  if (resp != NONE) {
    if (resp < 8 || resp > 30) return K_CZERWONY;
    if (resp < 12 || resp > 24) k = K_ZOLTY;
  }
  if (spo2 != NONE) {
    if (spo2 < 85) return K_CZERWONY;
    if (spo2 < 92) k = K_ZOLTY;
  }
  return k;
}

uint8_t ekgKod() {
  if (!ekgKontakt) return E_BRAK;
  const char *st = statusEKG();
  if (strncmp(st, "EKG w normie", 12) == 0) return E_OK;
  if (strncmp(st, "Kalib", 5) == 0) return E_KALIB;
  return E_NIE;
}

// Kategoria z surowych danych (logika v2, bez zmian). Uzywana do wykrycia CZARNEGO i na LCD w trakcie pomiaru.
//  CZARNY:   brak oddechu i brak tetna przy zalozonych czujnikach (palec lub elektrody);
//            bez akcelerometru: palec i elektrody zalozone, a ani pulsometr, ani EKG nie widza tetna
//  CZERWONY: tetno <40 lub >130, oddechy <8 lub >30, SpO2 < 85 %
//  ZOLTY:    tetno 40-50 lub 110-130, oddechy 8-12 lub 24-30, SpO2 < 92 %
uint8_t kategoria() {
  if (!aktywnyPomiar) return K_BRAK;
  float hrv    = tetnoBPM();
  bool maHR    = hrv > 0;
  bool maResp  = imuOK && skalibrowano && wynikOddechu && !bladKalibracji;
  bool kontakt = (pulsOK && palec) || (ekgKontakt && !ekgNasycenie);
  if (maResp && oddechyNaMinute == 0 && kontakt && !maHR && ekgKod() != E_OK) return K_CZARNY;
  // bez akcelerometru: CZARNY tylko gdy zalozone sa OBA czujniki (palec i elektrody), a zaden nie widzi tetna
  if (!MA_AKCELEROMETR && pulsOK && palec && ekgKontakt && !ekgNasycenie && !maHR && ekgKod() != E_OK) return K_CZARNY;
  if (!maHR && !maResp) return K_BRAK;
  uint8_t k = K_ZIELONY;
  if (maHR) {
    if (hrv < 40 || hrv > 130) return K_CZERWONY;
    if (hrv < 50 || hrv > 110) k = K_ZOLTY;
  }
  if (maResp) {
    if (oddechyNaMinute < 8 || oddechyNaMinute > 30) return K_CZERWONY;
    if (oddechyNaMinute < 12 || oddechyNaMinute > 24) k = K_ZOLTY;
  }
  if (spo2Wynik != 255) {
    if (spo2Wynik < 85) return K_CZERWONY;
    if (spo2Wynik < 92) k = K_ZOLTY;
  }
  return k;
}

uint32_t okresDla(uint8_t k) {
  if (k == K_ZOLTY) return OKRES_ZOLTY;
  if (k == K_CZERWONY || k == K_CZARNY) return OKRES_CZERWONY;
  return OKRES_ZIELONY;
}

// ======================  RADIO: nadawanie z ACK  =======================
// krotko = odbiorca zna nasz budzik i jestesmy na czas -> 2 proby z preambula 1,1 s;
// potem (albo od razu) 3 proby z preambula pilna 30,5 s.
bool nadajZAck(const Pkt &p, bool krotko) {
  if (!radioOK) return false;
  if (krotko) {
    for (uint8_t i = 0; i < 2; i++) {
      if (i) delay(random(100, 400));
      if (txPkt(p, PRE_SCHED) && waitAck(p.src, p.seq, ACK_WAIT_MS)) return true;
    }
    plog("[SIEC] brak ACK na krotka preambule -> tryb pilny\n");
  }
  for (uint8_t i = 0; i < TRIES - 1; i++) {
    if (i) delay(random(300, 900) * i);
    if (txPkt(p, PRE_LONG) && waitAck(p.src, p.seq, ACK_WAIT_MS)) return true;
  }
  return false;
}

// Raport wlasny. planowy = nadawany w zapowiedzianej chwili (tRaport).
bool wyslijRaport(uint8_t k, uint8_t hr, uint8_t resp, uint8_t spo2, uint8_t ekg) {
  if (!radioOK) return false;
  Pkt p;
  p.type = (k == K_CZERWONY || k == K_CZARNY || k == K_SOS) ? T_ALARM : T_DATA;
  p.src = MY_ID; p.seq = mySeq++ & 0x7F; p.ttl = TTL_START; p.hop = myHop; p.prev = MY_ID;
  p.cat = k; p.hr = hr; p.resp = resp; p.spo2 = spo2; p.ekg = ekg;
  p.ruch = MA_AKCELEROMETR ? (uint8_t)min(255.0f, ruchEMA * 1000.0f) : 0;
  p.bat = NONE;                                        // baterii tag nie mierzy
  p.reag = okAktywny();
  p.sosOdw = sosDoOdwolania && k != K_SOS;
  int32_t doPlanu = planowany ? (int32_t)(tRaport - millis()) : 0;
  p.nast = doPlanu > 1000 ? (uint16_t)((doPlanu + 500) / 1000) : 0;   // budzik dla odbiorcy (do logu)
  p.cel = (planowany && doPlanu > 1000) ? tRaport : 0;                  // txPkt przeliczy go tuz przed nadaniem
  if (pozycjaNalezna()) {                              // swieza pozycja (GPS albo ustalona)
    pozycjaDoPakietu(p);
    tPoz = millis(); pogorszenie = false;
  } else if (k == K_SOS && mamPoz) {                   // SOS: ostatnia znana pozycja
    p.gps = true; p.gpsSrc = ostPozSrc; p.lat = ostLat; p.lon = ostLon;
  }
  markSeen(p.src, p.seq);
  raporty++;
  bool krotko = zapowiedzOK && blisko(tZapowiedz, okresZap);
  if (!krotko) delay(random(0, 3000));                 // rozrzut, gdy kilka tagow odpowiada naraz
  ostatniAck = nadajZAck(p, krotko);
  radio.sleep();
  przerwa = true;
  if (ostatniAck && p.cel) { zapowiedzOK = true; tZapowiedz = p.cel; okresZap = (uint32_t)p.nast * 1000; }
  else zapowiedzOK = false;
  if (!ostatniAck) bezAck++;
  if (ostatniAck && p.sosOdw) sosDoOdwolania = false;
  char a[6], b[6], c[6];
  auto t = [](uint8_t v, char *s) -> const char * { if (v == NONE) return "brak"; snprintf(s, 6, "%u", v); return s; };
  plog("[TX %s %s] seq=%u %s tetno=%s oddech=%s SpO2=%s EKG=%s%s%s budzik=%us -> %s\n",
       p.type == T_ALARM ? "ALARM" : "DANE", krotko ? "krotko" : "pilnie", p.seq, KAT[k], t(hr, a), t(resp, b), t(spo2, c), EKGS[ekg & 3],
       p.reag ? " (reaguje)" : "", p.gps ? (p.gpsSrc ? " +poz GPS" : " +poz ustalona") : "", p.nast,
       ostatniAck ? "POTWIERDZONE" : "BRAK ACK (przekaznik poza zasiegiem?)");
  return ostatniAck;
}

// Przekazanie dalej. Dane/alarm: z ACK od nastepnego wezla; beacon: bez ACK; komenda: zawsze pilnie.
bool relayujeDla(uint8_t src) {                       // czy jestesmy przekaznikiem dla tego taga (0 = dla kogokolwiek)
  for (auto &o : okna) if (o.uzyte && o.src != 1 && (src == 0 || o.src == src)) return true;
  return false;
}

void przekaz(Pkt p, bool przyszedlPilnie, uint32_t tOdb) {
  uint32_t nastMs = (uint32_t)p.nast * 1000;
  p.cel = p.nast ? tOdb + nastMs : 0;                  // ta sama chwila co u nadawcy
  p.ttl--; p.prev = MY_ID;
  if (p.type == T_BEACON || p.type == T_DATA || p.type == T_ALARM) p.hop = myHop;
  uint8_t s = p.src & 15;
  bool krotko = fwdOK[s] && blisko(fwdT[s], fwdOkres[s]) && p.type != T_CMD && !przyszedlPilnie;
  delay(random(30, 200));
  if (p.type == T_BEACON) {
    p.pilny = !krotko;
    txPkt(p, krotko ? PRE_SCHED : PRE_LONG);
    plog("[BEACON>] przekazany %s, moj hop=%u\n", krotko ? "krotko" : "pilnie", myHop);
    fwdOK[s] = p.nast > 0; fwdT[s] = p.cel; fwdOkres[s] = nastMs;
  } else {
    bool ok = nadajZAck(p, krotko);
    if (ok) plog("[OK] pakiet %u/%u przekazany %s\n", p.src, p.seq, krotko ? "krotko" : "pilnie");
    else plog("[UWAGA] pakiet %u/%u: brak ACK od nastepnego wezla\n", p.src, p.seq);
    if (p.type != T_CMD) { fwdOK[s] = ok && p.nast > 0; fwdT[s] = p.cel; fwdOkres[s] = nastMs; }
  }
  radio.sleep();
}

void komenda(const Pkt &p) {
  if (p.cmd == CMD_RAPORT) {
    plog("[CMD] ratownik: \"dajcie info\"\n");
    if (CZUJNIKI && uzbrojony) pomiarTeraz = true;
  } else if (p.cmd == CMD_PRZYJETE && p.dst == MY_ID) {
    plog("[CMD] ratownik przyjal zgloszenie: Ratownik w drodze\n");
    if (CZUJNIKI) {
      komunikatT = millis(); if (!komunikatT) komunikatT = 1;
      lcdWlacz(); lcdPodswietlenie(true);
      lcdLinia(0, "Ratownik w drodze");
      lcdLinia(1, "Zostan na miejscu");
      buzzerSeria(1);
    }
  }
}

void obsluzPakiet(const Pkt &p, float rssi) {
  if (p.type == T_ACK || p.src == MY_ID) return;
  if (!allowedFrom(p.prev)) return;
  uint32_t tOdb = millis();
  bool wPlanie = oknoTrwa(p.prev, p.src);              // przyszedl w zapowiedzianym oknie?
  if (wasSeen(p.src, p.seq)) {                         // duplikat: tylko potwierdz ponownie
    if (p.type != T_BEACON) sendAck(p);
    return;
  }
  markSeen(p.src, p.seq);

  if (p.type == T_BEACON) {
    myHop = (p.hop + 1 > 6) ? 6 : p.hop + 1; hopStamp = millis();
    oknoUstaw(p.prev, p.src, p.nast);                  // budzik na nastepny beacon
    plog("[BEACON] od %u, moj hop=%u, nastepny za %u s (rssi %.0f)\n", p.src, myHop, p.nast, rssi);
    if (p.ttl > 1 && relayujeDla(0)) przekaz(p, p.pilny, tOdb);   // dalej tylko, gdy ktos za nami czeka
    return;
  }
  if (p.type == T_CMD) {
    sendAck(p);
    if (p.dst == 0 || p.dst == MY_ID) komenda(p);
    // dalej tylko, gdy ktos za nami czeka (komenda pilna kosztuje 30 s nadawania)
    if (p.dst != MY_ID && p.ttl > 1 && relayujeDla(p.dst)) przekaz(p, true, tOdb);
    return;
  }
  if (p.type == T_DATA || p.type == T_ALARM) {
    bool kierunek = (myHop == HOP_UNK || p.hop == HOP_UNK || myHop < p.hop);
    if (!kierunek) return;
    sendAck(p);
    oknoUstaw(p.prev, p.src, p.nast);                  // budzik na nastepny raport tego taga
    plog("[%s] od taga %u: %s %s, budzik %u s -> przekazuje (rssi %.0f)\n", p.type == T_ALARM ? "ALARM" : "DANE", p.src,
         KAT[p.cat > 5 ? 3 : p.cat], wPlanie ? "(planowy)" : "(pilny)", p.nast, rssi);
    if (p.ttl > 1) przekaz(p, !wPlanie, tOdb);
  }
}

// Nasluch: jeden CAD; gdy ktos nadaje, odbior i obsluga
void nasluch() {
  Pkt p; float rssi = 0;
  uint32_t t0 = millis();
  if (lplPoll(p, &rssi)) obsluzPakiet(p, rssi);
  if (millis() - t0 > (MA_AKCELEROMETR ? 1500UL : 5000UL)) przerwa = true;   // dluga dziura w probkach
  oknaSprzataj();
  if (myHop != HOP_UNK && millis() - hopStamp > HOP_VALID_MS) { myHop = HOP_UNK; plog("[SIEC] brak beaconu ratownika, hop nieznany\n"); }
}

// =========================  PRZYCISKI  ==========================
uint8_t ostatniHr() { return hN ? hHr[0] : NONE; }
uint8_t ostatniResp() { return hN ? hResp[0] : NONE; }
uint8_t ostatniSpo2() { return hN ? hSpo2[0] : NONE; }

void obsluzSOS() {                                     // natychmiast, bez czekania na pomiar
  plog("[SOS] pacjent wezwal pomoc\n");
  buzzerSeria(2);                                      // potwierdzenie dla pacjenta i otoczenia
  sosT = millis(); if (!sosT) sosT = 1; sosDoOdwolania = false;
  lcdWlacz(); lcdPodswietlenie(true);
  lcdLinia(0, "SOS wysylam...  "); lcdLinia(1, "                ");
  bool ok = wyslijRaport(K_SOS, ostatniHr(), ostatniResp(), ostatniSpo2(), ekgOst);
  if (!ok) ok = wyslijRaport(K_SOS, ostatniHr(), ostatniResp(), ostatniSpo2(), ekgOst);
  if (ok) buzzerSeria(1);
  lcdLinia(0, ok ? "SOS: ratownik   " : "SOS: brak odp.  ");
  lcdLinia(1, ok ? "powiadomiony    " : "nacisnij znowu  ");
  lcdNaPrzycisk = true; czasLcdOn = millis();
  pomiarTeraz = true;                                  // po SOS swiezy pomiar
}

void obsluzOK() {
  okT = millis(); if (!okT) okT = 1;
  lcdWlacz(); lcdPodswietlenie(true);
  lcdNaPrzycisk = true; czasLcdOn = millis();
  if (sosT) {                                          // OK po SOS: odwolanie wezwania
    plog("[OK] pacjent odwoluje SOS\n");
    sosT = 0; sosDoOdwolania = true;
    if (katOst == K_CZARNY) katOst = K_CZERWONY;
    lcdLinia(0, "SOS odwolane    "); lcdLinia(1, "wysylam...      ");
    bool ok = wyslijRaport(katOst, ostatniHr(), ostatniResp(), ostatniSpo2(), ekgOst);
    lcdLinia(1, ok ? "ratownik wie    " : "brak odp., OK   ");
    buzzerSeria(1);
  } else if (katOst == K_CZARNY) {
    plog("[OK] pacjent reaguje: CZARNY -> CZERWONY\n");
    katOst = K_CZERWONY;                               // buzzer milknie
    lcdLinia(0, "Reaguje: CZARNY "); lcdLinia(1, "-> CZERWONY     ");
    wyslijRaport(K_CZERWONY, ostatniHr(), ostatniResp(), ostatniSpo2(), ekgOst);
  } else {
    plog("[OK] pacjent reaguje (kategoria bez zmian)\n");
    lcdLinia(0, "OK: pacjent     "); lcdLinia(1, "reaguje         ");
  }
}

void demoSluchaj(uint32_t ms);
uint32_t czasSOS = 0, czasOK = 0;
void przyciskiPacjenta() {                            // SOS / OK (zwarcie do 3V3)
  if (!CZUJNIKI) return;
  static int ok0 = -1, sos0 = -1;                      // diagnostyka: log zmian stanu pinow
  int o = digitalRead(PIN_OK), sx = digitalRead(PIN_SOS);
  if (o != ok0) { ok0 = o; plog("[BTN] OK (D15) = %d\n", o); }
  if (sx != sos0) { sos0 = sx; plog("[BTN] SOS (D26) = %d\n", sx); }
  if (digitalRead(PIN_SOS) == HIGH && millis() - czasSOS > 10000) {
    delay(30); if (digitalRead(PIN_SOS) == HIGH) { czasSOS = millis(); obsluzSOS(); }
  }
  if (digitalRead(PIN_OK) == HIGH && millis() - czasOK > 3000) {
    delay(30); if (digitalRead(PIN_OK) == HIGH) { czasOK = millis(); obsluzOK(); }
  }
}

// START poza pomiarem: wlaczenie, pomiar teraz, przytrzymanie 3 s = wylaczenie
void przyciskStart() {
  if (!CZUJNIKI || digitalRead(PRZYCISK) != LOW) return;
  delay(30);
  if (digitalRead(PRZYCISK) != LOW) return;
  uint32_t t0 = millis();
  while (digitalRead(PRZYCISK) == LOW && millis() - t0 < 3000) delay(10);
  lcdWlacz(); lcdPodswietlenie(true);
  if (millis() - t0 >= 3000 && uzbrojony) {
    uzbrojony = false; planowany = false;
    if (katOst == K_CZARNY) katOst = K_BRAK;           // wylaczony tag nie piszczy
    gpsZasilanie(false);
    lcdLinia(0, "Tag wylaczony   "); lcdLinia(1, "START = wlacz   ");
    plog("[START] tag wylaczony (dalej przekazuje pakiety)\n");
    while (digitalRead(PRZYCISK) == LOW) delay(10);
    delay(3000);
    lcdUspij();
    return;
  }
  while (digitalRead(PRZYCISK) == LOW) delay(10);
  if (!uzbrojony) plog("[START] tag wlaczony\n");
  uzbrojony = true;
  lcdNaPrzycisk = true; czasLcdOn = millis();
  pomiarTeraz = true;
}

// =========================  POMIAR  ==========================
void czujnikiUspij() {
  if (pulsOK) sensor.shutDown();
  if (imuOK) {
    if (bmi160) { zapiszRejestr(0x7E, 0x10); delay(5); zapiszRejestr(0x7E, 0x14); }   // akcelerometr i zyroskop: suspend
    else zapiszRejestr(0x6B, 0x40);                                                  // MPU6050: sleep
  }
}

void czujnikiObudz() {
  imuOK = MA_AKCELEROMETR && inicjalizacjaIMU();       // ponowna inicjalizacja wybudza akcelerometr
  if (!pulsOK) pulsOK = inicjalizacjaPulsu();
}

void krok() {                                          // jeden obieg w trakcie pomiaru
  if (TRYB_DEMO) demoSluchaj(0);
  przyciskiPacjenta();
  unsigned long startPrzed = czasStartu;
  VitalTag();                                          // oryginalny pomiar (puls, oddech, EKG, START)
  if (czasStartu != startPrzed) { lcdNaPrzycisk = true; czasLcdOn = millis(); lcdWlacz(); lcdPodswietlenie(true); }
  if (lcdNaPrzycisk && millis() - czasLcdOn > LCD_PO_PRZYCISKU_MS) { lcdNaPrzycisk = false; if (!komunikatAktywny()) lcdPodswietlenie(false); }
  lcdOdswiez();
  gpsCzytaj();
  buzzerObsluz();
  if (nasluchTeraz()) nasluch();
}

// Jedno okno pomiaru. Gdy w trakcie dlugo nadawano/przekazywano, okno zaczyna sie od nowa.
bool zmierzOkno() {
  for (uint8_t proba = 0; proba < 3; proba++) {
    rozpocznijPomiar();
    przerwa = false;
    while (millis() - czasStartu < OKNO_POMIARU_MS) {
      krok();
      if (bladKalibracji || przerwa) break;
    }
    if (!przerwa) return true;
    plog("[POMIAR] przerwany przez nadawanie, liczony od nowa\n");
  }
  return false;
}

// Ustala nastepny planowy raport po wyslaniu raportu w kategorii k
void ustalPlan(uint8_t k, bool planowy) {
  uint32_t okres = okresDla(k);
  int32_t doPlanu = (int32_t)(tRaport - millis());
  if (!planowany) { tRaport = millis() + okres; planowany = true; return; }
  if (planowy) {
    tRaport += okres;                                  // bez dryfu harmonogramu
    if ((int32_t)(tRaport - millis()) < (int32_t)PRZED_RAPORTEM_MS) tRaport = millis() + okres;   // spoznienie
    return;
  }
  // raport nieplanowy (START, SOS, komenda): harmonogram zostaje, chyba ze stan wymaga czestszych raportow
  if (doPlanu > (int32_t)okres || doPlanu < (int32_t)PRZED_RAPORTEM_MS + 5000) tRaport = millis() + okres;
}

void cyklPomiaru(bool planowy) {
  wPomiarze = true;
  pomiarTeraz = false;
  czujnikiObudz();
  zmierzOkno();
  uint8_t hr, resp, spo2;
  surowe(hr, resp, spo2);
  bool czarny = (kategoria() == K_CZARNY);
  ekgOst = ekgKod();
  if (!czarny && historiaWazna()) {
    bool sH = skok(hr, hHr[0], 20, 25), sR = skok(resp, hResp[0], 6, 40), sS = skok(spo2, hSpo2[0], 5, 0);
    if (sH || sR || sS) {
      plog("[FILTR] nietypowa zmiana (%s%s%s) -> powtorka pomiaru\n", sH ? "tetno " : "", sR ? "oddech " : "", sS ? "SpO2" : "");
      uint8_t hr2, resp2, spo22;
      zmierzOkno();
      surowe(hr2, resp2, spo22);
      if (sH) hr = rozstrzygnij(hHr[0], hr, hr2, 20, 25);
      if (sR) resp = rozstrzygnij(hResp[0], resp, resp2, 6, 40);
      if (sS) spo2 = rozstrzygnij(hSpo2[0], spo2, spo22, 5, 0);
      czarny = (kategoria() == K_CZARNY);
    }
  }
  uint8_t k = czarny ? K_CZARNY : kategoriaZ(hr, resp, spo2);
  if (k == K_CZARNY && okAktywny()) k = K_CZERWONY;  // pacjent nacisnal OK: reaguje, wiec nie CZARNY
  uint8_t poprz = katOst;
  if (k != K_BRAK || !(katOst == K_CZERWONY || katOst == K_CZARNY)) katOst = k;   // brak danych nie konczy trybu pilnego
  if (powaga(katOst) > powaga(poprz)) pogorszenie = true;       // pozycja w najblizszym raporcie
  if (katOst == K_CZARNY && poprz != K_CZARNY) tBuzz = 0;       // od razu piski
  if (katOst == K_CZERWONY && poprz != K_CZERWONY && poprz != K_CZARNY) buzzerSeria(2);   // alarm: pogorszenie do czerwonego
  if (hr != NONE || resp != NONE || spo2 != NONE) zapiszHistorie(hr, resp, spo2);
  if (planowy) while ((int32_t)(tRaport - millis()) > 0) {      // czekamy na zapowiedziana chwile
    if (nasluchTeraz()) nasluch();
    delay(20);
  }
  ustalPlan(katOst, planowy);
  wyslijRaport(k, hr, resp, spo2, ekgOst);
  if (gpsWl && !pozycjaNalezna()) gpsZasilanie(false);
  while (lcdNaPrzycisk && !pomiarTeraz) krok();        // START: wyniki na zywo na LCD jeszcze przez chwile
  aktywnyPomiar = false;
  czujnikiUspij();
  if (!komunikatAktywny()) lcdUspij();
  wPomiarze = false;
  plog("[PLAN] %s, nastepny raport za %ld s. Raporty: %lu, bez ACK: %lu\n", KAT[katOst],
       (long)((int32_t)(tRaport - millis()) / 1000), (unsigned long)raporty, (unsigned long)bezAck);
}

// =========================  SEN  ==========================
// TRYB_DEMO: ciagly odbior zamiast snu. Obsluguje pakiety (komendy ratownika, przekazywanie) takze w trakcie pomiaru.
void demoSluchaj(uint32_t ms) {
  if (!radioOK) { delay(ms); return; }
  uint32_t t0 = millis();
  do {
    if (!rxArmed) { rxFlag = false; radio.setPreambleLength(PRE_RX); radio.startReceive(); rxArmed = true; }
    if (rxFlag) {
      rxFlag = false;
      uint8_t buf[32]; size_t len = radio.getPacketLength();
      int st = radio.readData(buf, len > sizeof(buf) ? sizeof(buf) : len);
      float rssi = radio.getRSSI();
      Pkt p;
      if (st == RADIOLIB_ERR_NONE && len <= sizeof(buf) && decode(buf, (uint8_t)len, p)) { rxArmed = false; obsluzPakiet(p, rssi); }
      else plog("[RX] odrzucony pakiet (odczyt %d, dlugosc %u)\n", st, (unsigned)len);
      rxArmed = false;
    }
    if (ms) delay(2);
  } while (millis() - t0 < ms);
}

void spij(uint32_t ms) {
  if (TRYB_DEMO && CZUJNIKI) { demoSluchaj(ms > 100 ? 100 : ms); return; }
  if (radioOK) radio.sleep();
  if (CZUJNIKI) {
    gpio_wakeup_enable((gpio_num_t)PRZYCISK, GPIO_INTR_LOW_LEVEL);
    gpio_wakeup_enable((gpio_num_t)PIN_SOS, GPIO_INTR_HIGH_LEVEL);
    gpio_wakeup_enable((gpio_num_t)PIN_OK, GPIO_INTR_HIGH_LEVEL);
    esp_sleep_enable_gpio_wakeup();
  }
  esp_sleep_enable_timer_wakeup((uint64_t)ms * 1000ULL);
  Serial.flush();
  esp_light_sleep_start();                             // RAM i stan pinow zostaja, millis() liczy dalej
}

// ============================================================
// ============  WYSWIETLACZ LCD 16x2 (modul I2C PCF8574)  ====
// ============================================================
// Adres 0x27 lub 0x3F jest wykrywany sam, na obu magistralach (Wire: 21/22, Wire1: 18/19).
// Najprosciej podlaczyc LCD rownolegle z pulsometrem: SDA->GPIO21, SCL->GPIO22.
// Sterownik wlasny (bez biblioteki). Odswiezanie: jeden wiersz co 0,5 s, zeby nie zaglodzic czujnikow.
// Jesli swieci podswietlenie, a tekstu nie widac: pokreć niebieskim potencjometrem (kontrast) z tylu modulu.

TwoWire *lcdBus = nullptr;
uint8_t lcdAddr = 0;
bool lcdOK = false;
unsigned long czasLcd = 0;
uint8_t lcdWiersz = 0;

const uint8_t LCD_RS = 0x01, LCD_EN = 0x04, LCD_BL = 0x08;
uint8_t lcdBL = 0;               // podswietlenie (wylaczane dla oszczedzania)

void lcdNibble(uint8_t n, bool rs) {

  uint8_t b = (uint8_t)((n << 4) | lcdBL | (rs ? LCD_RS : 0));

  lcdBus->beginTransmission(lcdAddr);
  lcdBus->write((uint8_t)(b | LCD_EN));
  lcdBus->write(b);
  lcdBus->endTransmission();
}

// Jeden bajt (2 polbajty) w jednej transmisji I2C: krotko blokuje magistrale

void lcdBajt(uint8_t v, bool rs) {

  uint8_t hi = (uint8_t)((v & 0xF0) | lcdBL | (rs ? LCD_RS : 0));
  uint8_t lo = (uint8_t)(((v << 4) & 0xF0) | lcdBL | (rs ? LCD_RS : 0));

  lcdBus->beginTransmission(lcdAddr);
  lcdBus->write((uint8_t)(hi | LCD_EN));
  lcdBus->write(hi);
  lcdBus->write((uint8_t)(lo | LCD_EN));
  lcdBus->write(lo);
  lcdBus->endTransmission();
}

bool lcdObecny(TwoWire &bus, uint8_t addr) {

  bus.beginTransmission(addr);
  return bus.endTransmission() == 0;
}

bool lcdInit() {

  const uint8_t adresy[2] = {0x27, 0x3F};

  for (int b = 0; b < 2 && !lcdOK; b++) {

    TwoWire &bus = (b == 0) ? Wire : Wire1;

    for (int a = 0; a < 2; a++) {

      if (lcdObecny(bus, adresy[a])) {

        lcdBus = &bus;
        lcdAddr = adresy[a];
        lcdOK = true;
        break;
      }
    }
  }

  if (!lcdOK) {

    Serial.println("[LCD] Nie znaleziono wyswietlacza (0x27/0x3F). Sprawdz SDA, SCL, VCC, GND.");
    return false;
  }

  Serial.printf("[LCD] Wyswietlacz na adresie 0x%02X (%s)\n", lcdAddr, lcdBus == &Wire ? "Wire 21/22" : "Wire1 18/19");

  // Inicjalizacja HD44780 w trybie 4-bitowym

  delay(50);
  lcdNibble(0x03, false); delay(5);
  lcdNibble(0x03, false); delay(5);
  lcdNibble(0x03, false); delay(1);
  lcdNibble(0x02, false); delay(1);

  lcdBajt(0x28, false);        // 4 bity, 2 wiersze
  lcdBajt(0x08, false);        // wyswietlacz wylaczony
  lcdBajt(0x01, false); delay(3);   // czyszczenie
  lcdBajt(0x06, false);        // kierunek wpisywania
  lcdBajt(0x0C, false);        // wlaczony, bez kursora

  return true;
}

void lcdLinia(uint8_t wiersz, const char *tekst) {

  lcdBajt(wiersz == 0 ? 0x80 : 0xC0, false);

  for (int i = 0; i < 16; i++)
    lcdBajt(tekst[i] ? (uint8_t)tekst[i] : (uint8_t)' ', true);
}

// Skrot EKG do 2-3 znakow: OK / NIE / .. / --

const char* lcdEKG() {

  const char *st = statusEKG();

  if (strncmp(st, "EKG w normie", 12) == 0) return "OK";
  if (strncmp(st, "Brak", 4) == 0)           return "--";
  if (strncmp(st, "Kalib", 5) == 0)          return "..";

  return "NIE";
}

void lcdOdswiez() {

  if (!lcdOK || komunikatAktywny())       // komunikat ratownika ma pierwszenstwo
    return;

  unsigned long teraz = millis();

  if (teraz - czasLcd < 500)
    return;

  czasLcd = teraz;

  char w[24];
  char a[8], b[8];

  if (lcdWiersz == 0) {

    // puls

    if (tetnoBPM() > 0)   snprintf(a, sizeof(a), "%d", (int)(tetnoBPM() + 0.5f));
    else if (!pulsOK)     snprintf(a, sizeof(a), "ERR");
    else if (!palec)      snprintf(a, sizeof(a), "--");
    else if (BPM <= 0)    snprintf(a, sizeof(a), "..");
    else                  snprintf(a, sizeof(a), "%d", (int)(BPM + 0.5f));

    // oddech

    if (!imuOK)               snprintf(b, sizeof(b), "ERR");
    else if (bladKalibracji)  snprintf(b, sizeof(b), "STR");
    else if (!skalibrowano)   snprintf(b, sizeof(b), "K");
    else if (!wynikOddechu)   snprintf(b, sizeof(b), "..");
    else                      snprintf(b, sizeof(b), "%d", oddechyNaMinute);

    char c3[6];
    if (spo2Wynik == 255) snprintf(c3, sizeof(c3), "--"); else snprintf(c3, sizeof(c3), "%u", spo2Wynik);
    if (MA_AKCELEROMETR) snprintf(w, sizeof(w), "P%s O%s S%s E:%s", a, b, c3, lcdEKG());
    else                 snprintf(w, sizeof(w), "P:%s S:%s E:%s", a, c3, lcdEKG());

  } else {

    // kategoria i wynik ostatniej wysylki (A:OK = przekaznik potwierdzil)

    snprintf(w, sizeof(w), "%-11s A:%s", KAT[aktywnyPomiar ? kategoria() : katOst], raporty == 0 ? ".." : (ostatniAck ? "OK" : "--"));
  }

  lcdLinia(lcdWiersz, w);

  lcdWiersz ^= 1;                // jeden wiersz na wywolanie
}

void lcdPodswietlenie(bool on) {

  lcdBL = on ? LCD_BL : 0;

  if (!lcdOK)
    return;

  lcdBus->beginTransmission(lcdAddr);
  lcdBus->write(lcdBL);
  lcdBus->endTransmission();
}

void lcdUspij() {

  if (!lcdOK)
    return;

  lcdBL = 0;
  lcdBajt(0x08, false);          // wyswietlacz wylaczony, bez podswietlenia
}

void lcdWlacz() {

  if (!lcdOK)
    return;

  lcdBajt(0x0C, false);          // wyswietlacz wlaczony (po lcdUspij)
}

void setup() {
  setCpuFrequencyMhz(80);                              // wystarczy do pomiarow i radia, mniej pradu
  if (CZUJNIKI) {
    buzzerCisza();
    setupSensors();                                    // Serial + czujniki (bez zmian)
    pinMode(PIN_SOS, INPUT_PULLDOWN);
    pinMode(PIN_OK, INPUT_PULLDOWN);
    Serial1.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);   // GPS: odbior + komendy uspienia
    gpsWl = true; gpsZasilanie(false);                 // po starcie GPS spi do pierwszej pozycji
    aktywnyPomiar = false;
  } else {
    Serial.begin(115200);
    delay(300);
  }
  pinMode(PIN_LORA_NSS, OUTPUT); digitalWrite(PIN_LORA_NSS, HIGH);
  SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
  randomSeed(esp_random());
  radioStart();
  Serial.printf("\nVital-Tag Net v4, %s ID=%u, nasluch pilny co %lu s + budzik w pakiecie\n",
                CZUJNIKI ? "VITAL-TAG" : "PRZEKAZNIK (bez czujnikow)", MY_ID, (unsigned long)(LPL_MS / 1000));
  if (CZUJNIKI) {
    lcdInit();
    lcdPodswietlenie(true);
    lcdLinia(0, "Vital-Tag ID 3  ");
    lcdLinia(1, "Nacisnij START  ");
    czasLcdOn = millis();
    lcdNaPrzycisk = true;
    buzzerSeria(1);                                    // test buzzera przy wlaczeniu
    Serial.println("Nacisnij START. Do tego czasu tag tylko przekazuje pakiety.");
  }
}

void loop() {
  if (!radioOK) {                                      // brak radia: probuj co 30 s
    radioStart();
    if (!radioOK) { spij(30000); return; }
  }
  if (!TRYB_DEMO && nasluchTeraz()) nasluch();

  uint32_t ms = doNasluchu();
  if (CZUJNIKI) {
    przyciskStart();
    przyciskiPacjenta();
    gpsCzytaj();
    buzzerObsluz();
    if (uzbrojony) {
      if (pomiarTeraz) cyklPomiaru(false);
      else if (planowany && (int32_t)(tRaport - millis()) <= (int32_t)PRZED_RAPORTEM_MS) cyklPomiaru(true);
      else if (!planowany) pomiarTeraz = true;
      // GPS: rozgrzewka przed raportem, w ktorym ma byc pozycja
      if (planowany && pozycjaNalezna() && (int32_t)(tRaport - millis()) <= (int32_t)(PRZED_RAPORTEM_MS + GPS_ROZGRZEWKA_MS)) gpsZasilanie(true);
    }
    if (lcdNaPrzycisk && millis() - czasLcdOn > LCD_PO_PRZYCISKU_MS) { lcdNaPrzycisk = false; if (!komunikatAktywny()) lcdUspij(); }
    if (komunikatT && !komunikatAktywny()) { komunikatT = 0; if (!lcdNaPrzycisk) lcdUspij(); }
    if (lcdNaPrzycisk || pomiarTeraz) { delay(20); return; }   // LCD swieci: krotkie petle, bez snu
    ms = doNasluchu();
    if (uzbrojony && planowany) {
      int32_t doPom = (int32_t)(tRaport - millis()) - (int32_t)PRZED_RAPORTEM_MS;
      if (!gpsWl && pozycjaNalezna()) doPom -= (int32_t)GPS_ROZGRZEWKA_MS;
      if (doPom < (int32_t)ms) ms = doPom > 5 ? (uint32_t)doPom : 5;
    }
    uint32_t b = doBuzzera();
    if (b < ms) ms = b > 5 ? b : 5;
  }
  if (ms < 5) ms = 5;
  spij(ms);
}
