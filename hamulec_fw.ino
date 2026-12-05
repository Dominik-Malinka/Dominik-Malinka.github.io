// =====================================================================
//  Sterownik hamulca kołowrotka – firmware
//  Płytka:     Seeed Studio XIAO ESP32-S3 (rdzeń Arduino-ESP32 3.x)
//  Biblioteka: NimBLE-Arduino 2.x (autor: h2zero)
//
//  Połączenia (zgodnie ze schematem wykonanej płytki):
//    D0  – środek dzielnika napięcia baterii 2 x 100 kΩ (+100 nF do GND)
//    D1  – enkoder kanał C1 (A)          D7 – enkoder kanał C2 (B)
//    D2  – DRV8838 EN (PWM)              D3 – DRV8838 PH (kierunek)
//    D8  – HX711 SCK                     D9 – HX711 DT
//  Sterownik silnika: Pololu DRV8838 w trybie PHASE/ENABLE (SLP podciągnięty na module).
//  HX711: liczba próbek/s zależy od wejścia RATE modułu (10 lub 80) – widać ją w aplikacji.
//  Ustawienie płytki w Arduino IDE: „USB CDC On Boot: Enabled” (Serial przez USB),
//  bo D7 = GPIO44 to wejście RX portu UART0, tu wykorzystane przez enkoder.
//
//  Konwencja znaków: duty > 0 = dokręcanie hamulca, duty < 0 = luzowanie.
//  Pozycja enkodera rośnie przy dokręcaniu (w razie potrzeby komendy MINV/EINV).
//
//  Komendy można wysyłać przez BLE albo przez Serial Monitor (115200, Enter).
//
//  Zmiany 1.1 (względem 1.0, uzgodnione dla strony v1.4):
//  - usunięto zdarzenia I6–I17, W42–W45, W47–W50, E81, E86, E87 wraz ze
//    zmiennymi służącymi tylko do nich; same funkcje (tarowanie, kalibracja,
//    limity, bazowanie, komendy) działają jak wcześniej, tylko bez komunikatu,
//  - po zakończeniu tarowania/kalibracji od razu odświeżana jest
//    charakterystyka ustawień (wcześniej najpóźniej po 2 s).
//
//  Zmiany 1.2 (strona v1.6):
//  - piny zgodne z wykonaną płytką (w 1.1 były z planu dla sterownika dwuwejściowego),
//  - sterowanie DRV8838: EN = PWM, PH = kierunek, zatrzymanie = EN w stanie niskim
//    (w 1.1 zatrzymanie ustawiało stan wysoki na obu wejściach, co dla DRV8838
//    oznaczało obrót z pełną prędkością),
//  - odczyt enkodera także z GPIO 32–48 (kanał C2 na D7 = GPIO44),
//  - drugi algorytm trybu automatycznego: progowo-przyrostowy z histerezą
//    (komenda ALG 1, nastawy DON, DOFF, STEP, PAUSE, TUP), zdarzenie E88.
//
//  WARIANT HYBRYDOWY 1.3H (strona v1.7H) – wersja do oceny, obok 1.2:
//  - jeden tryb automatyczny: powyżej wartości zadanej luzuje regulator PI,
//    poniżej progu F_L,on dokręca algorytm progowo-przyrostowy (kroki z przerwą,
//    histereza do F_L,off); pomiędzy nastawa się nie zmienia. Luzowanie ma
//    pierwszeństwo i przerywa krok dokręcania. Usunięto komendy ALG i TUP oraz E88.
//  - dokręcanie do położenia z chwili włączenia trybu (nastawa wędkarza) jest zawsze
//    dozwolone; ponad nie tylko przy zgodzie (komenda ZG: 0 – nigdy, 1 – zawsze,
//    do prób, 2 – gdy siła wskazuje poślizg szpuli wg charakterystyki hamulca)
//    i tylko do znanego limitu (charakterystyka: położenie, w którym szacowana siła
//    hamowania = wartość zadana; bez niej PMAX).
//  - charakterystyka hamulca: do 8 punktów (położenie, siła ruszenia szpuli)
//    zapisywanych komendą DPT, kasowanych DCLR; zdarzenia I6, W47, W48.
//  - narzędzia do testów: STREAM 1/0 – każda próbka HX711 na port USB (linie "S;..."),
//    MK 1/0 – znacznik (np. „szpula się kręci”) dopisywany do tych linii.
//
//  Zmiany 1.4H (strona v1.8H):
//  - siła w niutonach: F = G * (odczyt - offset) / scale, G = 9,81 m/s^2; kalibracja nadal
//    ciężarkiem o masie podanej w kg (CAL), więc scale to jednostki surowe na 1 kg masy,
//  - wartość zadana, siła maksymalna, progi, nastawy DON/DOFF, punkty charakterystyki,
//    telemetria (0,01 N) i zdarzenia w N; Kp w %/N, Ki w %/(N*s),
//  - nowe klucze NVS dla wielkości w N (stare nastawy w kg są pomijane, kalibracja zostaje).
//
//  Zmiany 1.6H (strona v1.11H), na bazie 1.4H (pliku 1.5H nie odnaleziono):
//  - próby bez wody (ciężarek ok. 50 g = 0,49 N, ciągnięcie ręką ok. 2 N): wartości domyślne
//    przeskalowane ok. 10 razy w dół – cel 1,0 N, siła maks. 3,0 N, próg napiętej żyłki 0,15 N,
//    DON 0,3 N, DOFF 0,1 N; wzmocnienia 10 razy w górę – Kp 40 %/N, Ki 20 %/(N*s); strefa
//    nieczułości PI max(0,05 N; 5% celu); najmniejsza siła punktu charakterystyki 0,1 N,
//  - dolne granice komend dla małych sił: TGT od 0,05 N, FMAX od 0,2 N, DON od 0,02 N,
//    CAL od 0,01 kg,
//  - nowe klucze NVS dla celu, sił, progów i wzmocnień (po wgraniu program startuje
//    z nowymi wartościami; kalibracja, limit, kierunki i korekta baterii zostają),
//  - komenda DEF: przywraca domyślne nastawy sił i regulatora (bez kalibracji i limitów),
//  - komenda HOME2: bazowanie automatyczne – w lewo do oporu (zero), w prawo do oporu
//    (limit górny = opór minus margines), potem powrót do położenia sprzed bazowania;
//    w trakcie bazowania stan regulatora w telemetrii = faza bazowania (1–4),
//  - HOME (tylko w lewo) zostaje; brak jakiegokolwiek ruchu enkodera przy bazowaniu daje E86,
//  - zdarzenia: I7 bazowanie zakończone, W42 brak pomiaru akumulatora, W49 bazowanie
//    przerwane (1 – brak oporu w 60 s, 2 – za mały zakres pokrętła), E86 brak impulsów enkodera.
//  Wszystkie nastawy regulatora to wartości startowe do strojenia na stanowisku.
// =====================================================================

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include "soc/gpio_reg.h"

#define FW_VERSION "1.6H"

static const float G_ACC = 9.81f;     // m/s^2 – przeliczenie masy ciężarka kalibracyjnego na siłę

// ----------------------------- PINY ----------------------------------
static const uint8_t PIN_BAT    = D0;   // GPIO1
static const uint8_t PIN_ENC_A  = D1;   // GPIO2
static const uint8_t PIN_ENC_B  = D7;   // GPIO44
static const uint8_t PIN_M_EN   = D2;   // GPIO3, PWM
static const uint8_t PIN_M_PH   = D3;   // GPIO4, kierunek
static const uint8_t PIN_HX_SCK = D8;   // GPIO7
static const uint8_t PIN_HX_DT  = D9;   // GPIO8

// ----------------------------- BLE UUID ------------------------------
#define UUID_SVC "6a4e0001-6c2b-4f5e-9a3d-1f0c2b7e9a10"
#define UUID_TEL "6a4e0002-6c2b-4f5e-9a3d-1f0c2b7e9a10"   // telemetria: READ | NOTIFY, 20 B
#define UUID_CMD "6a4e0003-6c2b-4f5e-9a3d-1f0c2b7e9a10"   // komendy:    WRITE | WRITE_NR, tekst
#define UUID_CFG "6a4e0004-6c2b-4f5e-9a3d-1f0c2b7e9a10"   // ustawienia: READ, JSON
#define UUID_LOG "6a4e0005-6c2b-4f5e-9a3d-1f0c2b7e9a10"   // zdarzenia:  NOTIFY, 12 B

// ----------------------------- KODY ZDARZEŃ --------------------------
// 1–39 informacje, 40–79 ostrzeżenia, 80–119 błędy (opisy w aplikacji)
enum : uint8_t {
  I_BOOT = 1, I_BLE_CONN = 2, I_BLE_DISC = 3, I_MODE_MAN = 4, I_MODE_AUTO = 5, I_DMAP_PT = 6, I_HOME = 7,
  W_BAT_LOW = 40, W_OVERLOAD = 41, W_BAT_NONE = 42, W_JOG_TIMEOUT = 46, W_DMAP_BAD = 47, W_DMAP_PT = 48,
  W_HOME = 49,
  E_HX_TIMEOUT = 80, E_NOT_CAL = 82, E_STALL = 83, E_ENC_DIR = 84, E_BAT_CRIT = 85, E_NO_ENC = 86
};

// ----------------------------- PARAMETRY STAŁE -----------------------
static const uint32_t PWM_FREQ   = 20000;
static const uint8_t  PWM_BITS   = 10;
static const int      PWM_MAX    = (1 << PWM_BITS) - 1;
static const int      MIN_DUTY   = 25;     // % – minimum, przy którym silnik rusza
static const int      HOME_DUTY  = 35;     // % – bazowanie (od niego zależy, przy jakim momencie silnik „trafi na opór”)
static const int32_t  POS_TOL    = 5;      // imp. – tolerancja pozycji bazowej
static const uint32_t HOME_TIMEOUT_MS = 60000; // brak oporu w tym czasie – bazowanie przerwane
static const uint32_t HOME_START_MS   = 600;   // rozruch: przez ten czas brak ruchu nie oznacza oporu
static const uint32_t HOME_STILL_MS   = 300;   // brak impulsów przez ten czas = opór
static const uint32_t HOME_PAUSE_MS   = 300;   // postój między lewym a prawym oporem
static const int32_t  HOME_MOVE_MIN   = 10;    // imp. – mniejsza zmiana to nie ruch (luz, drgania)
static const int32_t  HOME_MIN_RANGE  = 100;   // imp. – mniejszy zakres pokrętła uznawany za błąd
static const int      HOME_MARGIN_PCT = 5;     // % zakresu – limit górny tyle przed prawym oporem
static const int32_t  HOME_MARGIN_MIN = 20;    // imp. – margines co najmniej tyle
static const uint32_t CTRL_MS    = 20;     // okres regulatora (50 Hz)
static const uint32_t TEL_MS     = 50;     // okres telemetrii (20 Hz)
static const uint32_t BAT_MS     = 500;
static const uint32_t JOG_WDT_MS = 600;    // brak odświeżenia komendy J -> stop
static const uint32_t STALL_MS   = 400;
static const uint32_t HX_TIMEOUT_MS = 500;
static const int      AVG_N      = 40;     // próbki do tarowania/kalibracji (~0,5 s)

// ----------------------------- USTAWIENIA (NVS) ----------------------
struct Settings {
  int32_t offset = 0;      // odczyt HX711 bez obciążenia
  float   scale  = 0;      // jednostki surowe na 1 kg masy ciężarka kalibracyjnego (0 = brak kalibracji)
  // wartości domyślne 1.6H dobrane do prób bez wody (ok. 0,5–2 N); na łowisku ok. 10 razy większe siły
  float   target = 1.0f;   // N – wartość zadana w trybie auto
  float   fmax   = 3.0f;   // N – siła maksymalna (bezpieczeństwo)
  float   thr    = 0.15f;  // N – próg napięcia żyłki
  float   kp     = 40.0f;  // %/N
  float   ki     = 20.0f;  // %/(N*s)
  uint8_t maxd   = 80;     // % – maks. wypełnienie PWM
  int32_t pmax   = 0;      // imp. – górny limit pozycji (0 = brak limitów)
  float   bcal   = 1.0f;   // korekta pomiaru baterii
  bool    minv   = false;  // odwrócenie kierunku silnika
  bool    einv   = false;  // odwrócenie kierunku enkodera
  float   don    = 0.3f;   // N – odległość progu rozpoczęcia dokręcania od wartości zadanej
  float   doff   = 0.1f;   // N – odległość progu końca dokręcania od wartości zadanej (doff < don)
  int32_t step   = 200;    // imp. – przyrost położenia pokrętła w jednym kroku dokręcania
  uint16_t pause = 400;    // ms – przerwa po zatrzymaniu ruchu przed kolejnym krokiem
  uint8_t zg     = 0;      // zgoda na dokręcanie ponad nastawę wędkarza: 0 nigdy, 1 zawsze, 2 wg charakterystyki
  float   slk    = 0.85f;  // poślizg, gdy F >= slk * szacowana siła hamowania (ZG 2)
} S;

// charakterystyka hamulca: siła, przy której szpula rusza, w funkcji położenia pokrętła
static const int DM_N = 8;
struct DMap { uint8_t n = 0; int32_t pos[DM_N]; float f[DM_N]; } DM;
bool dmValid = false;            // co najmniej 2 punkty, siła niemalejąca z położeniem

Preferences prefs;
void updateCfg();                 // definicja w części BLE, używana też po tarowaniu/kalibracji

// 1.6H: klucze z sufiksem 6 dla celu, sił, progów i wzmocnień – nastawy z 1.4H (cel 20 N itd.)
// nie są wczytywane, więc po wgraniu obowiązują nowe wartości domyślne
void saveSettings() {
  prefs.putInt("off", S.offset);   prefs.putFloat("scale", S.scale);
  prefs.putFloat("tgt6", S.target); prefs.putFloat("fmax6", S.fmax);
  prefs.putFloat("thr6", S.thr);   prefs.putFloat("kp6", S.kp);
  prefs.putFloat("ki6", S.ki);     prefs.putUChar("maxd", S.maxd);
  prefs.putInt("pmax", S.pmax);    prefs.putFloat("bcal", S.bcal);
  prefs.putBool("minv", S.minv);   prefs.putBool("einv", S.einv);
  prefs.putFloat("don6", S.don);
  prefs.putFloat("doff6", S.doff); prefs.putInt("step", S.step);
  prefs.putUShort("pause", S.pause); prefs.putUChar("zg", S.zg);
  prefs.putFloat("slk", S.slk);
}
void loadSettings() {
  S.offset = prefs.getInt("off", S.offset);   S.scale  = prefs.getFloat("scale", S.scale);
  S.target = prefs.getFloat("tgt6", S.target); S.fmax  = prefs.getFloat("fmax6", S.fmax);
  S.thr    = prefs.getFloat("thr6", S.thr);   S.kp     = prefs.getFloat("kp6", S.kp);
  S.ki     = prefs.getFloat("ki6", S.ki);     S.maxd   = prefs.getUChar("maxd", S.maxd);
  S.pmax   = prefs.getInt("pmax", S.pmax);    S.bcal   = prefs.getFloat("bcal", S.bcal);
  S.minv   = prefs.getBool("minv", S.minv);   S.einv   = prefs.getBool("einv", S.einv);
  S.don    = prefs.getFloat("don6", S.don);
  S.doff   = prefs.getFloat("doff6", S.doff); S.step   = prefs.getInt("step", S.step);
  S.pause  = prefs.getUShort("pause", S.pause); S.zg   = prefs.getUChar("zg", S.zg);
  S.slk    = prefs.getFloat("slk", S.slk);
}
// DEF: domyślne nastawy sił i regulatora; kalibracja, limit pozycji, kierunki i korekta baterii bez zmian
void defaultSettings() {
  const Settings d;
  S.target = d.target; S.fmax = d.fmax; S.thr = d.thr; S.kp = d.kp; S.ki = d.ki; S.maxd = d.maxd;
  S.don = d.don; S.doff = d.doff; S.step = d.step; S.pause = d.pause; S.zg = d.zg; S.slk = d.slk;
}
bool calibrated() { return fabsf(S.scale) > 1.0f; }

// ---- charakterystyka hamulca ----
void dmCheck() {
  dmValid = DM.n >= 2;
  for (int i = 1; i < DM.n; i++) if (DM.pos[i] <= DM.pos[i - 1] || DM.f[i] < DM.f[i - 1]) dmValid = false;
}
void dmSave() { prefs.putBytes("dmapN", &DM, sizeof(DM)); }
void dmLoad() {
  if (prefs.getBytesLength("dmapN") == sizeof(DM)) prefs.getBytes("dmapN", &DM, sizeof(DM));
  if (DM.n > DM_N) DM.n = 0;
  dmCheck();
}
// szacowana siła hamowania dla położenia p (interpolacja liniowa, poza zakresem – wartość skrajna)
float dragAt(int32_t p) {
  if (!dmValid) return NAN;
  if (p <= DM.pos[0]) return DM.f[0];
  for (int i = 1; i < DM.n; i++)
    if (p <= DM.pos[i]) return DM.f[i - 1] + (DM.f[i] - DM.f[i - 1]) * (float)(p - DM.pos[i - 1]) / (float)(DM.pos[i] - DM.pos[i - 1]);
  return DM.f[DM.n - 1];
}
// położenie, przy którym szacowana siła hamowania równa się f (bez wychodzenia poza zmierzony zakres)
int32_t posForDrag(float f) {
  if (f <= DM.f[0]) return DM.pos[0];
  for (int i = 1; i < DM.n; i++)
    if (f <= DM.f[i]) {
      float df = DM.f[i] - DM.f[i - 1];
      if (df <= 0) return DM.pos[i - 1];
      return DM.pos[i - 1] + (int32_t)lroundf((f - DM.f[i - 1]) / df * (float)(DM.pos[i] - DM.pos[i - 1]));
    }
  return DM.pos[DM.n - 1];
}

// ----------------------------- STAN -----------------------------------
enum : uint8_t { MODE_MAN = 0, MODE_AUTO = 1, MODE_HOME = 2 };
enum : uint8_t { REG_NONE = 0, REG_IDLE = 1, REG_HOLD = 2, REG_LOOSEN = 3, REG_RETURN = 4, REG_OVERLOAD = 5, REG_TIGHTEN = 6 };

uint8_t  mode = MODE_MAN;
uint8_t  regState = REG_NONE;
int      jogDuty = 0;
uint32_t lastJogMs = 0;
int32_t  basePos = 0;
float    integ = 0;
bool     zeroKnown = false;
bool     overload = false;
uint8_t  activeErr = 0;

float    force = 0;           // N
int32_t  rawFilt = 0;
bool     hxOk = false;
bool     hxSat = false;
uint32_t lastHxMs = 0;
int      sps = 0;

float    batMv = 0;
bool     batLow = false, batCrit = false, batPresent = false;

int      motorDuty = 0;
// bazowanie (1.6H): fazy – 1 w lewo do oporu, 2 postój, 3 w prawo do oporu, 4 powrót
enum : uint8_t { HP_NONE = 0, HP_LEFT = 1, HP_PAUSE = 2, HP_RIGHT = 3, HP_BACK = 4 };
uint8_t  homePhase = HP_NONE;
bool     homeFull = false;       // HOME2: obie strony; HOME: tylko w lewo
bool     homeMoved = false;      // czy w bieżącej fazie enkoder pokazał ruch
bool     homeLeftStill = false;  // faza 1 bez ruchu (pokrętło mogło już stać przy lewym oporze)
uint32_t homeStart = 0, homeLastMove = 0;
int32_t  homeLastPos = 0, homeStartPos = 0;
int32_t  homeOrigPos = 0;        // położenie sprzed bazowania (po fazie 1 przeliczone na nowe zero)
int32_t  homeBackTgt = 0;
int8_t   homeBackDir = 0;

// ----------------------------- DZIENNIK ZDARZEŃ -----------------------
struct LogE { uint32_t t; uint32_t seq; uint8_t code; int32_t val; };
static const int LOG_N = 48;
LogE     logs[LOG_N];
uint32_t logSeq = 0, logNext = 0;

void logEv(uint8_t code, int32_t val = 0) {
  LogE &e = logs[logSeq % LOG_N];
  e.t = millis(); e.seq = logSeq; e.code = code; e.val = val;
  logSeq++;
  if (code >= 80) activeErr = code;
  Serial.printf("[%8lu] %c%u val=%ld\n", (unsigned long)e.t,
                code >= 80 ? 'E' : (code >= 40 ? 'W' : 'I'), code, (long)val);
}

// ----------------------------- ENKODER --------------------------------
volatile int32_t encRaw = 0;
volatile uint8_t encPrev = 0;
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
static const DRAM_ATTR int8_t QDEC[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

static inline uint32_t IRAM_ATTR gpioIn(uint8_t g) {   // odczyt bezpieczny także przy wyłączonym cache flash
  return g < 32 ? (REG_READ(GPIO_IN_REG) >> g) & 1 : (REG_READ(GPIO_IN1_REG) >> (g - 32)) & 1;
}
static inline uint8_t IRAM_ATTR encReadAB() {
  return (uint8_t)((gpioIn(PIN_ENC_A) << 1) | gpioIn(PIN_ENC_B));
}
void IRAM_ATTR encISR() {
  uint8_t s = encReadAB();
  portENTER_CRITICAL_ISR(&encMux);
  encRaw += QDEC[(encPrev << 2) | s];
  encPrev = s;
  portEXIT_CRITICAL_ISR(&encMux);
}
int32_t encGet() {
  portENTER_CRITICAL(&encMux); int32_t v = encRaw; portEXIT_CRITICAL(&encMux);
  return S.einv ? -v : v;
}
void encSet(int32_t v) {
  portENTER_CRITICAL(&encMux); encRaw = S.einv ? -v : v; portEXIT_CRITICAL(&encMux);
}

// ----------------------------- SILNIK ---------------------------------
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmInit() { ledcAttach(PIN_M_EN, PWM_FREQ, PWM_BITS); }
void pwmOut(int v) { ledcWrite(PIN_M_EN, v); }
#else
void pwmInit() { ledcSetup(0, PWM_FREQ, PWM_BITS); ledcAttachPin(PIN_M_EN, 0); }
void pwmOut(int v) { ledcWrite(0, v); }
#endif

// DRV8838 (PHASE/ENABLE): EN = 0 – oba wyjścia w stanie niskim (hamowanie silnika),
// EN = PWM – obrót z prędkością zależną od wypełnienia, kierunek wybiera PH.
uint32_t lastMotorMs = 0;        // ostatnia chwila pracy silnika (okno szczytu siły zaczyna się po niej)
void motorSet(int duty) {
  duty = constrain(duty, -100, 100);
  motorDuty = duty;
  if (duty != 0) lastMotorMs = millis();
  int d = S.minv ? -duty : duty;
  if (d == 0) { pwmOut(0); return; }
  digitalWrite(PIN_M_PH, d < 0 ? HIGH : LOW);
  pwmOut(abs(d) * PWM_MAX / 100);
}

// ----------------------------- HX711 ----------------------------------
portMUX_TYPE hxMux = portMUX_INITIALIZER_UNLOCKED;

int32_t hxRead() {               // kanał A, wzmocnienie 128 (25 impulsów zegara)
  uint32_t v = 0;
  portENTER_CRITICAL(&hxMux);    // SCK w stanie wysokim > 60 µs usypia HX711
  for (int i = 0; i < 24; i++) {
    digitalWrite(PIN_HX_SCK, HIGH); delayMicroseconds(1);
    v = (v << 1) | (uint32_t)digitalRead(PIN_HX_DT);
    digitalWrite(PIN_HX_SCK, LOW);  delayMicroseconds(1);
  }
  digitalWrite(PIN_HX_SCK, HIGH); delayMicroseconds(1);
  digitalWrite(PIN_HX_SCK, LOW);  delayMicroseconds(1);
  portEXIT_CRITICAL(&hxMux);
  if (v & 0x800000) v |= 0xFF000000;
  return (int32_t)v;
}

// uśrednianie do tarowania i kalibracji
enum : uint8_t { OP_NONE = 0, OP_TARE, OP_CAL };
uint8_t avgOp = OP_NONE; int avgCnt = 0; int64_t avgAcc = 0; float calMass = 0;

int32_t med3[3]; uint8_t medI = 0; bool medFull = false;
float   emaRaw = 0; bool emaInit = false;
uint16_t spsCount = 0; uint32_t spsT0 = 0;
bool     hxNew = false;          // nowa, poprawna próbka siły (dla algorytmu progowo-przyrostowego)

// największa siła z ostatnich 10 s, ale tylko od ostatniego ruchu silnika (do zapisu punktu
// charakterystyki): 100 przedziałów po 100 ms
static const int PK_N = 100;
float    pkMax[PK_N]; uint32_t pkId[PK_N];
void peakAdd(uint32_t now, float f) {
  uint32_t id = now / 100; int k = id % PK_N;
  if (pkId[k] != id) { pkId[k] = id; pkMax[k] = f; } else if (f > pkMax[k]) pkMax[k] = f;
}
float peakLast(uint32_t now) {
  uint32_t id = now / 100, idMin = lastMotorMs / 100 + 1; float m = NAN;
  if (id >= (uint32_t)PK_N && id - PK_N + 1 > idMin) idMin = id - PK_N + 1;
  for (int k = 0; k < PK_N; k++)
    if (pkId[k] >= idMin && pkId[k] <= id && (isnan(m) || pkMax[k] > m)) m = pkMax[k];
  return m;
}

// narzędzia do testów: każda próbka na port USB i znacznik ustawiany z aplikacji
bool streamOn = false, marker = false;

void hxStep() {
  uint32_t now = millis();
  if (digitalRead(PIN_HX_DT) == LOW) {
    int32_t r = hxRead();
    lastHxMs = now; spsCount++;
    bool sat = (r >= 0x7FFFFF || r <= -0x800000);
    if (sat) {
      hxSat = true; hxOk = false;
      return;
    }
    hxSat = false;
    hxOk = true;

    // mediana z 3 próbek (usuwa pojedyncze zakłócenia) + filtr wykładniczy
    med3[medI] = r; medI = (medI + 1) % 3; if (medI == 0) medFull = true;
    int32_t m = r;
    if (medFull) {
      int32_t a = med3[0], b = med3[1], c = med3[2];
      m = max(min(a, b), min(max(a, b), c));
    }
    if (!emaInit) { emaRaw = m; emaInit = true; } else emaRaw += 0.35f * (m - emaRaw);
    rawFilt = (int32_t)emaRaw;
    force = calibrated() ? G_ACC * (emaRaw - S.offset) / S.scale : 0;
    hxNew = true;
    if (calibrated()) peakAdd(now, force);
    if (streamOn) {  // czas ms; surowy odczyt; siła N; położenie imp.; wypełnienie %; tryb; stan regulatora;
                     // znacznik; szacowana siła hamowania N (-1 = brak charakterystyki lub zera)
      int32_t p = encGet();
      float fh = (dmValid && zeroKnown) ? dragAt(p) : -1.0f;
      Serial.printf("S;%lu;%ld;%.3f;%ld;%d;%u;%u;%d;%.3f\n", (unsigned long)now, (long)r, force, (long)p,
                    motorDuty, mode, regState, marker ? 1 : 0, fh);
    }

    if (avgOp != OP_NONE) {
      avgAcc += m; avgCnt++;
      if (avgCnt >= AVG_N) {
        int32_t avg = (int32_t)(avgAcc / avgCnt);
        if (avgOp == OP_TARE) {
          S.offset = avg; saveSettings();
        } else {
          float sc = (avg - S.offset) / calMass;
          if (fabsf(sc) >= 50.0f) { S.scale = sc; saveSettings(); }   // za mała zmiana sygnału: bez zmian
        }
        avgOp = OP_NONE;
        updateCfg();
      }
    }
  } else if (hxOk && now - lastHxMs > HX_TIMEOUT_MS) {
    hxOk = false; logEv(E_HX_TIMEOUT);
  } else if (!hxOk && lastHxMs == 0 && now > 2000 && activeErr != E_HX_TIMEOUT) {
    logEv(E_HX_TIMEOUT);                                    // czujnik nie odpowiada od startu
  }

  if (now - spsT0 >= 1000) {
    sps = spsCount; spsCount = 0; spsT0 = now;
  }
}

// ----------------------------- BATERIA --------------------------------
uint32_t lastBatMs = 0;
void batStep() {
  uint32_t now = millis();
  if (now - lastBatMs < BAT_MS) return;
  lastBatMs = now;
  uint32_t s = 0;
  for (int i = 0; i < 16; i++) s += analogReadMilliVolts(PIN_BAT);
  float mv = s / 16.0f * 2.0f * S.bcal;            // dzielnik 1:2
  batMv = (batMv == 0) ? mv : batMv + 0.3f * (mv - batMv);
  batPresent = batMv > 2500;
  static bool batNoneLogged = false;               // W42 raz, do ponownego pojawienia się pomiaru
  if (!batPresent && now >= 3000 && !batNoneLogged) { batNoneLogged = true; logEv(W_BAT_NONE, (int32_t)batMv); }
  if (batPresent) batNoneLogged = false;
  if (!batPresent || now < 3000) return;

  if (!batLow && batMv < 3400) { batLow = true; logEv(W_BAT_LOW, (int32_t)batMv); }
  else if (batLow && batMv > 3500) batLow = false;
  if (!batCrit && batMv < 3300) {
    batCrit = true; logEv(E_BAT_CRIT, (int32_t)batMv);
    if (mode != MODE_MAN) { mode = MODE_MAN; logEv(I_MODE_MAN, 2); }
    jogDuty = 0;
  } else if (batCrit && batMv > 3450) batCrit = false;
}

// ----------------------------- REGULACJA -------------------------------
uint32_t lastMoveMs = 0; int32_t stallRefPos = 0; int stallDir = 0; uint32_t lastStallLog = 0;
uint32_t dirStartMs = 0; int32_t dirStartPos = 0; int dirSign = 0;
int32_t lastPosForMove = 0; uint32_t lastPosChangeMs = 0;

void stopAll(uint8_t errCode, int32_t val) {
  jogDuty = 0; integ = 0;
  if (mode != MODE_MAN) { mode = MODE_MAN; logEv(I_MODE_MAN, 1); }
  motorSet(0);
  logEv(errCode, val);
}

int applyLimits(int duty, int32_t pos) {
  if (S.pmax <= 0 || !zeroKnown) return duty;
  if (duty > 0 && pos >= S.pmax) duty = 0;
  if (duty < 0 && pos <= 0) duty = 0;
  return duty;
}

// ---- bazowanie na oporze ----
// HOME:  faza 1 – w lewo (luzowanie) do oporu, tam zero.
// HOME2: faza 1, postój, faza 3 – w prawo (dokręcanie) do oporu, limit górny = opór minus
//        margines, faza 4 – powrót do położenia sprzed bazowania (w granicach 0…limit),
//        żeby bazowanie nie zmieniało ustawienia hamulca.
// Opór = silnik zasilany, a enkoder nie daje impulsów przez HOME_STILL_MS.
void homePhaseStart(uint8_t ph) {
  homePhase = ph; homeStart = homeLastMove = millis();
  homeStartPos = homeLastPos = encGet(); homeMoved = false;
}
void homeBegin(bool full) {
  jogDuty = 0; integ = 0; mode = MODE_HOME; homeFull = full;
  homeOrigPos = encGet(); homeLeftStill = false;
  homePhaseStart(HP_LEFT);
}
void homeEnd() { homePhase = HP_NONE; mode = MODE_MAN; updateCfg(); }
void homeFail(uint8_t code, int32_t val) { motorSet(0); homeEnd(); logEv(code, val); }

bool homeStalled(int32_t pos, uint32_t now) {
  if (pos != homeLastPos) {
    homeLastPos = pos; homeLastMove = now;
    if (abs(pos - homeStartPos) > HOME_MOVE_MIN) homeMoved = true;
  }
  return now - homeStart > HOME_START_MS && now - homeLastMove > HOME_STILL_MS;
}

int homeStep(int32_t pos) {
  uint32_t now = millis();
  if (homePhase != HP_PAUSE && now - homeStart > HOME_TIMEOUT_MS) { homeFail(W_HOME, 1); return 0; }

  switch (homePhase) {
  case HP_LEFT:
    if (!homeStalled(pos, now)) return -HOME_DUTY;
    motorSet(0);
    if (!homeMoved) {
      // tylko w lewo: nie da się odróżnić oporu od braku enkodera
      if (!homeFull) { homeFail(E_NO_ENC, 0); return 0; }
      homeLeftStill = true;                         // rozstrzygnie faza 3
    }
    homeOrigPos -= pos;                             // położenie sprzed bazowania względem nowego zera
    encSet(0); zeroKnown = true;
    prefs.putInt("pos", 0); prefs.putBool("zk", true);
    if (!homeFull) { homeEnd(); logEv(I_HOME, 0); return 0; }
    homePhaseStart(HP_PAUSE);
    return 0;

  case HP_PAUSE:
    if (now - homeStart >= HOME_PAUSE_MS) homePhaseStart(HP_RIGHT);
    return 0;

  case HP_RIGHT: {
    if (!homeStalled(pos, now)) return HOME_DUTY;
    motorSet(0);
    if (!homeMoved) {                               // brak ruchu w obie strony: brak sygnału enkodera
      if (homeLeftStill) homeFail(E_NO_ENC, 0); else homeFail(W_HOME, 2);
      return 0;
    }
    if (pos < HOME_MIN_RANGE) { homeFail(W_HOME, 2); return 0; }
    int32_t margin = max(HOME_MARGIN_MIN, pos * HOME_MARGIN_PCT / 100);
    S.pmax = pos - margin; saveSettings();
    homeBackTgt = constrain(homeOrigPos, (int32_t)0, S.pmax);
    homePhaseStart(HP_BACK);
    homeBackDir = (homeBackTgt > pos) ? 1 : -1;      // tu zawsze -1: cel jest poniżej prawego oporu
    return 0;
  }

  case HP_BACK: {
    // koniec po minięciu celu w kierunku ruchu (silnik dobiega kilkadziesiąt impulsów) albo na oporze
    bool reached = homeBackDir > 0 ? pos >= homeBackTgt - POS_TOL : pos <= homeBackTgt + POS_TOL;
    if (reached || homeStalled(pos, now)) {
      motorSet(0); homeEnd(); logEv(I_HOME, S.pmax);
      return 0;
    }
    return homeBackDir * HOME_DUTY;
  }

  default:
    homeEnd();
    return 0;
  }
}

// ---- tryb automatyczny: luzowanie regulatorem PI, dokręcanie algorytmem progowo-przyrostowym ----
// Strefy siły wokół wartości zadanej r (db – strefa nieczułości PI):
//   F > r + db           – luzowanie PI (pierwszeństwo, przerywa krok dokręcania),
//   F <= F_L,on = r-don  – początek serii dokręcania; seria trwa, dopóki F < F_L,off = r - doff,
//   pomiędzy             – nastawa bez zmian.
int8_t   q = 0;                  // seria dokręcania: 1 trwa, 0 brak
bool     stepActive = false;     // trwa ruch do położenia docelowego u*
int8_t   stepDir = 0;
int32_t  stepTarget = 0;
bool     anyStep = false;        // czy od włączenia trybu wykonano już krok
uint32_t stepStopMs = 0;         // chwila zatrzymania ostatniego ruchu

void hybReset() { q = 0; stepActive = false; stepDir = 0; anyStep = false; hxNew = false; integ = 0; }

// czy szpula oddaje żyłkę wg charakterystyki: siła bliska szacowanej sile hamowania
bool slipByMap(int32_t pos) {
  if (!dmValid || !zeroKnown) return false;
  float fh = dragAt(pos);
  return fh > 0 && force >= S.slk * fh;
}

// górna granica położenia dla dokręcania: nastawa wędkarza, a przy zgodzie – znany limit
int32_t tightenLimit(int32_t pos) {
  bool z = force >= S.thr && (S.zg == 1 || (S.zg == 2 && slipByMap(pos)));
  int32_t lim = basePos;
  if (z && zeroKnown) {
    int32_t up = INT32_MIN;
    if (dmValid) up = posForDrag(S.target);              // hamulec nie mocniejszy niż wartość zadana
    else if (S.pmax > 0) up = S.pmax;
    if (S.pmax > 0 && up > S.pmax) up = S.pmax;
    if (up > lim) lim = up;
  }
  return lim;
}

int hybStep(float dt, int32_t pos, uint32_t now) {
  const float r = S.target;
  float db = fmaxf(0.05f, 0.05f * r);              // strefa nieczułości regulatora PI (1.6H: dolna granica 0,05 N)
  float e  = force - r;
  if (force > S.thr && e > db) {                   // siła za duża: luzuj (regulator PI)
    if (stepActive) { stepActive = false; stepStopMs = now; }
    q = 0;
    float imax = 100.0f / fmaxf(S.ki, 0.01f);      // ograniczenie całki
    integ = constrain(integ + e * dt, 0.0f, imax);
    regState = REG_LOOSEN;
    float u = S.kp * e + S.ki * integ;
    return -(int)constrain(u, (float)MIN_DUTY, (float)S.maxd);
  }
  integ = 0;

  if (hxNew) {                                     // decyzja o dokręcaniu przy każdej nowej próbce
    hxNew = false;
    bool low = (q == 1) ? (force < r - S.doff) : (force <= r - S.don);
    int32_t lim = tightenLimit(pos);
    q = (low && lim > pos + POS_TOL) ? 1 : 0;
    if (stepActive && q != 1) { stepActive = false; stepStopMs = now; }
    if (!stepActive && q == 1 && (!anyStep || now - stepStopMs >= S.pause)) {
      int32_t tgt = pos + S.step;                  // u* = u + Δu
      if (tgt > lim) tgt = lim;
      if (tgt - pos > POS_TOL) { stepTarget = tgt; stepDir = 1; stepActive = true; anyStep = true; }
    }
  }
  if (q == 1) regState = (pos < basePos - POS_TOL) ? REG_RETURN : REG_TIGHTEN;
  else regState = (force > S.thr) ? REG_HOLD : REG_IDLE;
  if (!stepActive) return 0;
  if (pos >= stepTarget - POS_TOL) { stepActive = false; stepStopMs = now; return 0; }   // cel osiągnięty
  return (int)S.maxd;
}

// szybki nadzór kroku: wywoływany w każdym przebiegu pętli, żeby silnik zatrzymał się
// blisko celu, a nie dopiero przy następnym wywołaniu regulatora (co 20 ms)
void stepSupervise(uint32_t now) {
  if (mode != MODE_AUTO || !stepActive) return;
  int32_t pos = encGet();
  if (stepDir > 0 ? pos >= stepTarget - POS_TOL : pos <= stepTarget + POS_TOL) {
    motorSet(0); stepActive = false; stepStopMs = now;
  }
}

void controlStep(float dt) {
  int32_t pos = encGet();
  uint32_t now = millis();
  int duty = 0;
  regState = REG_NONE;
  bool forceOk = hxOk && calibrated();

  if (forceOk && force > S.fmax) {
    if (!overload) { overload = true; logEv(W_OVERLOAD, (int32_t)(force * 100)); }
  } else if (overload && (!forceOk || force < 0.9f * S.fmax)) overload = false;

  if (mode == MODE_AUTO && !forceOk) {             // bez pomiaru siły nie ma regulacji
    mode = MODE_MAN; logEv(I_MODE_MAN, 3);
  }
  if (mode == MODE_MAN && jogDuty != 0 && now - lastJogMs > JOG_WDT_MS) {
    jogDuty = 0; logEv(W_JOG_TIMEOUT);
  }

  if (batCrit) duty = 0;
  else if (mode == MODE_HOME) { duty = homeStep(pos); if (mode == MODE_HOME) regState = homePhase; }
  else if (overload) {
    duty = -(int)S.maxd; regState = REG_OVERLOAD;
    if (stepActive) { stepActive = false; stepStopMs = now; }   // przeciążenie przerywa krok
  }
  else if (mode == MODE_MAN) {
    duty = jogDuty;
    if (duty > 0 && forceOk && force > 0.9f * S.fmax) duty = 0;   // nie dokręcaj przy dużej sile
  } else if (mode == MODE_AUTO) duty = hybStep(dt, pos, now);

  if (mode != MODE_HOME) duty = applyLimits(duty, pos);
  motorSet(duty);

  // wykrywanie ruchu
  if (pos != lastPosForMove) { lastPosForMove = pos; lastPosChangeMs = now; }

  // zablokowanie silnika (brak impulsów enkodera mimo zasilania)
  int dir = (duty > 0) - (duty < 0);
  if (abs(duty) < 20 || dir != stallDir || mode == MODE_HOME) {
    stallDir = dir; stallRefPos = pos; lastMoveMs = now;
  } else if (pos != stallRefPos) {
    stallRefPos = pos; lastMoveMs = now;
  } else if (now - lastMoveMs > STALL_MS) {
    if (now - lastStallLog > 2000) { stopAll(E_STALL, pos); lastStallLog = now; }
    else { jogDuty = 0; motorSet(0); }
    lastMoveMs = now;
  }

  // zgodność kierunku enkodera z kierunkiem silnika
  if (abs(duty) >= 30 && mode != MODE_HOME) {
    if (dir != dirSign) { dirSign = dir; dirStartMs = now; dirStartPos = pos; }
    else if (now - dirStartMs > 300) {
      int32_t d = pos - dirStartPos;
      if ((int64_t)d * dir < 0 && abs(d) > 10) stopAll(E_ENC_DIR, d);
      dirStartMs = now; dirStartPos = pos;
    }
  } else dirSign = 0;
}

// zapis pozycji, gdy silnik stoi (przywracana po ponownym włączeniu)
int32_t savedPos = INT32_MIN; uint32_t idleSince = 0;
void posSaveStep() {
  uint32_t now = millis();
  if (motorDuty != 0) { idleSince = now; return; }
  if (now - idleSince < 1500) return;
  int32_t p = encGet();
  if (p != savedPos) { prefs.putInt("pos", p); prefs.putBool("zk", zeroKnown); savedPos = p; }
}

// ----------------------------- BLE ------------------------------------
NimBLECharacteristic *chTel, *chCmd, *chCfg, *chLog;
QueueHandle_t cmdQ;
volatile bool evConn = false, evDisc = false; volatile int discReason = 0;
bool bleConnected = false;
volatile bool restartReq = false;

class ServerCB : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, NimBLEConnInfo& info) override { evConn = true; }
  void onDisconnect(NimBLEServer* s, NimBLEConnInfo& info, int reason) override {
    discReason = reason; evDisc = true;
    NimBLEDevice::startAdvertising();
  }
};
class CmdCB : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    NimBLEAttValue v = c->getValue();
    char buf[32] = {0};
    size_t n = v.length(); if (n > sizeof(buf) - 1) n = sizeof(buf) - 1;
    memcpy(buf, v.data(), n);
    xQueueSend(cmdQ, buf, 0);
  }
};

void updateCfg() {
  char b[512];
  int n = snprintf(b, sizeof(b),
    "{\"fw\":\"%s\",\"off\":%ld,\"scale\":%.3f,\"tgt\":%.2f,\"fmax\":%.2f,\"thr\":%.2f,"
    "\"kp\":%.1f,\"ki\":%.1f,\"maxd\":%u,\"pmax\":%ld,\"bcal\":%.4f,\"minv\":%d,\"einv\":%d,"
    "\"sps\":%d,\"base\":%ld,\"zk\":%d,\"don\":%.2f,\"doff\":%.2f,\"step\":%ld,"
    "\"pause\":%u,\"zg\":%u,\"slk\":%.2f,\"dmok\":%d,\"dm\":[",
    FW_VERSION, (long)S.offset, S.scale, S.target, S.fmax, S.thr, S.kp, S.ki, (unsigned)S.maxd,
    (long)S.pmax, S.bcal, S.minv ? 1 : 0, S.einv ? 1 : 0, sps, (long)basePos, zeroKnown ? 1 : 0,
    S.don, S.doff, (long)S.step, (unsigned)S.pause, (unsigned)S.zg, S.slk, dmValid ? 1 : 0);
  for (int i = 0; i < DM.n && n < (int)sizeof(b) - 24; i++)       // punkty charakterystyki [położenie, siła]
    n += snprintf(b + n, sizeof(b) - n, "%s[%ld,%.2f]", i ? "," : "", (long)DM.pos[i], DM.f[i]);
  n += snprintf(b + n, sizeof(b) - n, "]}");
  if (n > (int)sizeof(b) - 1) n = sizeof(b) - 1;
  chCfg->setValue((uint8_t*)b, (size_t)n);
}

struct __attribute__((packed)) Tel {
  uint32_t t;      // ms od uruchomienia
  int16_t  f;      // siła, 0,01 N
  int32_t  pos;    // pozycja pokrętła, impulsy enkodera
  uint16_t bat;    // napięcie baterii, mV
  uint8_t  mode;   // bity 0–3 tryb, bity 4–7 stan regulatora
  uint8_t  flags;  // b0 HX ok, b1 skalibrowany, b2 limity, b3 ruch, b4 przeciążenie, b5 bateria niska, b6 zero znane, b7 bateria krytyczna
  int8_t   duty;   // wypełnienie PWM, %
  uint8_t  err;    // aktywny kod błędu (0 = brak)
  int32_t  raw;    // przefiltrowany odczyt HX711
};
static_assert(sizeof(Tel) == 20, "Telemetria musi miescic sie w 20 B");

void sendTel() {
  Tel t;
  int32_t pos = encGet();
  t.t = millis();
  t.f = (int16_t)constrain(lroundf(force * 100), -32768L, 32767L);
  t.pos = pos;
  t.bat = (uint16_t)constrain(lroundf(batMv), 0L, 65535L);
  t.mode = (mode & 0x0F) | (regState << 4);
  t.flags = (hxOk ? 1 : 0) | (calibrated() ? 2 : 0) | ((S.pmax > 0 && zeroKnown) ? 4 : 0)
          | ((millis() - lastPosChangeMs < 150) ? 8 : 0) | (overload ? 16 : 0) | (batLow ? 32 : 0)
          | (zeroKnown ? 64 : 0) | (batCrit ? 128 : 0);
  t.duty = (int8_t)motorDuty;
  t.err = activeErr;
  t.raw = rawFilt;
  chTel->setValue((uint8_t*)&t, sizeof(t));
  chTel->notify();
}

uint32_t lastLogSendMs = 0;
void logPump() {
  if (!bleConnected) return;
  uint32_t oldest = logSeq > (uint32_t)LOG_N ? logSeq - LOG_N : 0;
  if (logNext < oldest) logNext = oldest;
  if (logNext >= logSeq || millis() - lastLogSendMs < 15) return;
  const LogE &e = logs[logNext % LOG_N];
  uint8_t b[12];
  uint16_t seq16 = (uint16_t)e.seq;
  memcpy(b, &e.t, 4); memcpy(b + 4, &seq16, 2); b[6] = e.code; b[7] = 0; memcpy(b + 8, &e.val, 4);
  chLog->setValue(b, sizeof(b));
  chLog->notify();
  logNext++; lastLogSendMs = millis();
}

void bleInit() {
  NimBLEDevice::init("Hamulec");
  NimBLEServer* srv = NimBLEDevice::createServer();
  srv->setCallbacks(new ServerCB());
  NimBLEService* svc = srv->createService(UUID_SVC);
  chTel = svc->createCharacteristic(UUID_TEL, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  chCmd = svc->createCharacteristic(UUID_CMD, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  chCfg = svc->createCharacteristic(UUID_CFG, NIMBLE_PROPERTY::READ);
  chLog = svc->createCharacteristic(UUID_LOG, NIMBLE_PROPERTY::NOTIFY);
  chCmd->setCallbacks(new CmdCB());
  updateCfg();
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->setName("Hamulec");
  adv->addServiceUUID(UUID_SVC);
  adv->start();
}

// ----------------------------- KOMENDY --------------------------------
bool argIn(float a, float lo, float hi) {
  if (isnan(a) || a < lo || a > hi) return false;
  return true;
}

void handleCmd(char* s) {
  char* save = nullptr;
  char* name = strtok_r(s, " \r\n", &save);
  if (!name) return;
  for (char* p = name; *p; p++) *p = toupper(*p);
  char* argS = strtok_r(nullptr, " \r\n", &save);
  float a = argS ? (float)atof(argS) : NAN;
  bool cfgChanged = false;

  if (!strcmp(name, "J")) {                         // J <duty>: ruch ręczny, odświeżany co ~200 ms
    if (mode != MODE_MAN) return;
    if (batCrit) return;
    jogDuty = isnan(a) ? 0 : constrain((int)a, -100, 100);
    if (jogDuty != 0 && abs(jogDuty) < MIN_DUTY) jogDuty = jogDuty > 0 ? MIN_DUTY : -MIN_DUTY;
    jogDuty = constrain(jogDuty, -(int)S.maxd, (int)S.maxd);
    lastJogMs = millis();
  }
  else if (!strcmp(name, "MAN"))  { jogDuty = 0; integ = 0; if (mode != MODE_MAN) { mode = MODE_MAN; logEv(I_MODE_MAN, 0); } }
  else if (!strcmp(name, "AUTO")) {
    if (!calibrated()) { logEv(E_NOT_CAL); return; }
    if (!hxOk || batCrit) return;
    jogDuty = 0; hybReset(); basePos = encGet(); mode = MODE_AUTO;     // nastawa wędkarza = położenie w chwili włączenia
    logEv(I_MODE_AUTO, (int32_t)(S.target * 100));
    cfgChanged = true;
  }
  else if (!strcmp(name, "STOP")) { jogDuty = 0; integ = 0; mode = MODE_MAN; homePhase = HP_NONE; motorSet(0); }
  else if (!strcmp(name, "TGT"))  { if (argIn(a, 0.05f, S.fmax)) { S.target = a; cfgChanged = true; } }
  else if (!strcmp(name, "FMAX")) {
    if (argIn(a, 0.2f, 300.0f)) { S.fmax = a; if (S.target > a) S.target = a; cfgChanged = true; }
  }
  else if (!strcmp(name, "DEF"))  {                 // domyślne nastawy sił i regulatora
    if (mode == MODE_AUTO) { mode = MODE_MAN; jogDuty = 0; motorSet(0); logEv(I_MODE_MAN, 0); }
    defaultSettings(); integ = 0; cfgChanged = true;
  }
  else if (!strcmp(name, "THR"))  { if (argIn(a, 0.0f, 50.0f))  { S.thr = a;  cfgChanged = true; } }
  else if (!strcmp(name, "KP"))   { if (argIn(a, 0.0f, 500.0f)) { S.kp = a;   cfgChanged = true; } }
  else if (!strcmp(name, "KI"))   { if (argIn(a, 0.0f, 500.0f)) { S.ki = a;   cfgChanged = true; } }
  else if (!strcmp(name, "MAXD")) { if (argIn(a, 20.0f, 100.0f)) { S.maxd = (uint8_t)a; cfgChanged = true; } }
  else if (!strcmp(name, "DON"))  { if (argIn(a, 0.02f, 50.0f) && a > S.doff) { S.don = a; cfgChanged = true; } }
  else if (!strcmp(name, "DOFF")) { if (argIn(a, 0.0f, 50.0f) && a < S.don)  { S.doff = a; cfgChanged = true; } }
  else if (!strcmp(name, "STEP")) { if (argIn(a, 10.0f, 20000.0f)) { S.step = (int32_t)a; cfgChanged = true; } }
  else if (!strcmp(name, "PAUSE")) { if (argIn(a, 0.0f, 5000.0f)) { S.pause = (uint16_t)a; cfgChanged = true; } }
  else if (!strcmp(name, "ZG"))   { if (argIn(a, 0.0f, 2.0f)) { S.zg = (uint8_t)lroundf(a); cfgChanged = true; } }
  else if (!strcmp(name, "SLK"))  { if (argIn(a, 0.5f, 1.2f)) { S.slk = a; cfgChanged = true; } }
  else if (!strcmp(name, "DPT")) {                  // punkt charakterystyki: bieżące położenie + największa siła
                                                    // z ostatnich 10 s od zatrzymania silnika
    float pk = peakLast(millis());
    int why = 0;
    if (mode != MODE_MAN) why = 1;
    else if (!zeroKnown) why = 2;
    else if (!calibrated()) why = 3;
    else if (isnan(pk) || pk < fmaxf(S.thr, 0.1f)) why = 4;   // 1.6H: było 1 N
    if (why) { logEv(W_DMAP_PT, why); return; }
    int32_t p = encGet();
    int i = 0;
    while (i < DM.n && DM.pos[i] < p - 50) i++;
    if (i < DM.n && DM.pos[i] <= p + 50) { DM.pos[i] = p; DM.f[i] = pk; }       // to samo położenie (±50 imp.): zastąp
    else {
      if (DM.n >= DM_N) { logEv(W_DMAP_PT, 5); return; }
      for (int j = DM.n; j > i; j--) { DM.pos[j] = DM.pos[j - 1]; DM.f[j] = DM.f[j - 1]; }
      DM.pos[i] = p; DM.f[i] = pk; DM.n++;
    }
    dmCheck(); dmSave();
    logEv(I_DMAP_PT, (int32_t)lroundf(pk * 100));
    if (DM.n >= 2 && !dmValid) logEv(W_DMAP_BAD, DM.n);
  }
  else if (!strcmp(name, "DCLR")) { DM.n = 0; dmCheck(); dmSave(); }
  else if (!strcmp(name, "STREAM")) { streamOn = !isnan(a) && a >= 0.5f; }
  else if (!strcmp(name, "MK"))   { marker = !isnan(a) && a >= 0.5f; }
  else if (!strcmp(name, "TARE")) { avgOp = OP_TARE; avgCnt = 0; avgAcc = 0; }
  else if (!strcmp(name, "CAL"))  { if (argIn(a, 0.01f, 50.0f)) { calMass = a; avgOp = OP_CAL; avgCnt = 0; avgAcc = 0; } }
  else if (!strcmp(name, "ZERO")) { encSet(0); zeroKnown = true; prefs.putInt("pos", 0); prefs.putBool("zk", true); cfgChanged = true; }
  else if (!strcmp(name, "PMAX")) {
    int32_t p = encGet();
    if (!zeroKnown || p <= POS_TOL) return;          // najpierw zero; limit musi być powyżej zera
    S.pmax = p; cfgChanged = true;
  }
  else if (!strcmp(name, "PCLR")) { S.pmax = 0; cfgChanged = true; }
  else if (!strcmp(name, "HOME"))  { if (batCrit) return; homeBegin(false); }   // tylko w lewo, zero
  else if (!strcmp(name, "HOME2")) { if (batCrit) return; homeBegin(true); }    // zero i limit górny
  else if (!strcmp(name, "BCAL")) {
    if (argIn(a, 2.5f, 4.5f) && batMv > 1000) {
      float uncal = batMv / S.bcal;
      S.bcal = a * 1000.0f / uncal; batMv = a * 1000.0f;
      cfgChanged = true;
    }
  }
  else if (!strcmp(name, "MINV")) { motorSet(0); S.minv = !S.minv; cfgChanged = true; }
  else if (!strcmp(name, "EINV")) { int32_t p = encGet(); S.einv = !S.einv; encSet(p); cfgChanged = true; }
  else if (!strcmp(name, "CLR"))  { activeErr = 0; }
  else if (!strcmp(name, "LOGS")) { logNext = 0; }
  else if (!strcmp(name, "CFG"))  { /* tylko odświeżenie konfiguracji */ }
  else if (!strcmp(name, "RST"))  { restartReq = true; }
  else return;                                      // nieznana komenda: ignorowana

  if (cfgChanged) saveSettings();
  updateCfg();
}

// komendy z Serial Monitora (do testów bez telefonu)
char serBuf[32]; uint8_t serLen = 0;
void serialStep() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (serLen) { serBuf[serLen] = 0; handleCmd(serBuf); serLen = 0; }
    } else if (serLen < sizeof(serBuf) - 1) serBuf[serLen++] = c;
  }
}

// ----------------------------- SETUP / LOOP ---------------------------
uint32_t lastCtrlMs = 0, lastTelMs = 0, lastPrintMs = 0, lastCfgMs = 0;

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT); digitalWrite(LED_BUILTIN, HIGH);   // dioda aktywna stanem niskim

  prefs.begin("hamulec", false);
  loadSettings();
  dmLoad();

  pinMode(PIN_M_PH, OUTPUT); digitalWrite(PIN_M_PH, LOW);
  pwmInit(); motorSet(0);

  pinMode(PIN_ENC_A, INPUT_PULLUP); pinMode(PIN_ENC_B, INPUT_PULLUP);
  encPrev = encReadAB();
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encISR, CHANGE);

  pinMode(PIN_HX_DT, INPUT); pinMode(PIN_HX_SCK, OUTPUT); digitalWrite(PIN_HX_SCK, LOW);
  analogReadResolution(12);

  cmdQ = xQueueCreate(8, 32);
  logEv(I_BOOT, (int32_t)esp_reset_reason());

  zeroKnown = prefs.getBool("zk", false);
  int32_t p = prefs.getInt("pos", 0);
  encSet(p); savedPos = p;

  bleInit();
  lastJogMs = lastMoveMs = lastPosChangeMs = idleSince = millis();
}

void loop() {
  uint32_t now = millis();

  hxStep();
  batStep();
  serialStep();

  char cmd[32];
  while (xQueueReceive(cmdQ, cmd, 0) == pdTRUE) handleCmd(cmd);

  if (evConn) { evConn = false; bleConnected = true; logEv(I_BLE_CONN); }
  if (evDisc) {
    evDisc = false;
    bleConnected = NimBLEDevice::getServer()->getConnectedCount() > 0;
    logEv(I_BLE_DISC, discReason);
    if (mode == MODE_MAN) jogDuty = 0;                // tryb automatyczny działa dalej bez telefonu
  }

  if (now - lastCtrlMs >= CTRL_MS) { controlStep((now - lastCtrlMs) / 1000.0f); lastCtrlMs = now; }
  stepSupervise(now);
  posSaveStep();

  if (bleConnected && now - lastTelMs >= TEL_MS) { sendTel(); lastTelMs = now; }
  if (now - lastCfgMs >= 2000) { updateCfg(); lastCfgMs = now; }   // odświeża m.in. liczbę próbek/s
  logPump();

  // dioda: świeci przy połączeniu, miga przy aktywnym błędzie
  bool led = activeErr ? ((now / 250) % 2) : bleConnected;
  digitalWrite(LED_BUILTIN, led ? LOW : HIGH);

  if (!streamOn && now - lastPrintMs >= 1000) {     // przy strumieniu próbek bez wiersza stanu
    lastPrintMs = now;
    Serial.printf("F=%.2f N raw=%ld pos=%ld bat=%.2f V tryb=%u reg=%u duty=%d sps=%d err=%u\n",
                  force, (long)rawFilt, (long)encGet(), batMv / 1000.0f, mode, regState, motorDuty, sps, activeErr);
  }

  if (restartReq) { motorSet(0); delay(200); ESP.restart(); }
}
