/*
  Labirinto_ESP32 e0r2: ESP32 DEVKIT V1 + due TowerPro MG945 (labirinto inclinabile 2-DOF).
  Comandato da PC via seriale 115200 8N1 (Contract A v1.0).
  Servo 0 = lato X (GPIO25), servo 1 = lato Y (GPIO26). Cablaggio: schematic_e0r1.

  Novita' e0r2 rispetto a e0r0:
  - Issue #1 risolto: usa API ESP-IDF LEDC non bloccanti (driver/ledc.h) e scrive il PWM
    solo quando il valore cambia, eliminando il blocco da ~40 ms di ledcWrite su core 3.3.12.
  - Issue #2 risolto: salto diretto (zero rampa) sia in S sia in T per massima reattivita' PID
    ed eliminazione dello stiction sui micro-passi; rampa dolce conservata solo sul watchdog.

  PRIMA DI ABILITARE (A): servi alimentati da alimentatore esterno, GND in comune.
  A porta il PWM al NEUTRO: il servo puo' scattare dalla posizione in cui si trova.
  P stacca il PWM (GPIO LOW) ma NON toglie potenza ai servi: per l'arresto fisico
  usare l'interruttore dell'alimentazione dei servi (SW1).

  Arduino IDE: DOIT ESP32 DEVKIT V1; pacchetto esp32 by Espressif Systems 3.x.
  Il firmware non muove nulla all'accensione: parte FERMO, impulsi assenti.
*/

#include <Arduino.h>
#include <esp_arduino_version.h>
#include <driver/ledc.h>
#include <driver/gpio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "Questo sketch richiede esp32 by Espressif Systems versione 3.x o successiva."
#endif

// ---------------------------------------------------------------------------
// COSTANTI (unico blocco). Valori iniziali = scelta provvisoria, da sostituire con le
// misure del banco (passi 1-4 della procedura, Design_firmware_e0r0.md par. 8).
// ---------------------------------------------------------------------------
#define VERSIONE_FW "e0r2"

constexpr uint8_t  GPIO_SERVO[2]   = {25, 26};       // confermato: 25=X (Servo 0), 26=Y (Servo 1)
constexpr int32_t  NEUTRO_US[2]    = {1456, 1558};   // misurato su tavola montata in bolla (passo 1)
constexpr int32_t  MIN_US[2]       = {1000, 1000};   // escursione 1000..2000 verificata senza urti meccanici (passo 3)
constexpr int32_t  MAX_US[2]       = {2000, 2000};   // escursione 1000..2000 verificata senza urti meccanici (passo 3)
constexpr double   US_PER_GRADO[2] = {11.1, 11.1};   // stima da sweep ~45 deg / 500 us
constexpr int8_t   VERSO[2]        = {-1, -1};       // misurato: aumentando i us il braccetto scende (-1)
constexpr double   TILT_MAX_DEG    = 6.0;            // passo 4 (geometria attuale: ~7-8 gradi)
constexpr int32_t  RAMPA_US_PER_PASSO = 10;          // usato SOLO al rientro watchdog (10 us / 20 ms = 500 us/s)
constexpr uint32_t WATCHDOG_MS     = 500;            // piano D1
constexpr bool     TARATURA_MISURATA = true;         // abilitato dopo taratura su tavola montata

// Geometria della cinematica inversa [mm], provvisoria (Contract B v1.0).
// Origine a meta' tra gli assi dello snodo, z verso l'alto.
constexpr double Z_ASSE_INF_MM      = -18.0;  // asse snodo inferiore (pitch)
constexpr double DIST_ASSI_MM       = 36.0;   // z_upper: distanza asse superiore dal inferiore
constexpr double R_ATTACCO_MM       = 100.0;  // attacco sul piano, distanza in pianta
constexpr double Z_ATTACCO_MM       = 18.0;   // attacco sul piano, quota nel sistema del piano
constexpr double R_ALBERO_MM        = 80.0;   // albero servo, distanza in pianta
constexpr double Z_ALBERO_MM        = -21.0;  // albero servo, quota
constexpr double BRACCETTO_MM       = 20.0;   // r
constexpr double ASTA_MM            = 57.0;   // L

// PWM (ESP-IDF LEDC low-speed, 50 Hz, 16-bit)
constexpr uint32_t FREQUENZA_HZ       = 50;
constexpr uint8_t  RISOLUZIONE_BIT    = 16;
constexpr uint32_t PERIODO_US         = 1000000UL / FREQUENZA_HZ;
constexpr ledc_mode_t    LEDC_MODE    = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t   LEDC_TIMER   = LEDC_TIMER_0;
constexpr ledc_channel_t LEDC_CH[2]   = {LEDC_CHANNEL_0, LEDC_CHANNEL_1};

constexpr uint32_t PASSO_MS       = 20;    // ciclo rampa watchdog a 50 Hz
constexpr uint32_t TEL_MS         = 100;   // telemetria a 10 Hz
constexpr size_t   RIGA_MAX       = 48;    // caratteri utili per riga
constexpr size_t   RIGA_OUT_MAX   = 200;   // buffer delle righe in uscita (TEL/CFG)
// Un T con |roll| o |pitch| oltre questo limite e' ERR SINTASSI: evita rich enormi (1e300)
// che troncherebbero la riga TEL oltre RIGA_OUT_MAX.
constexpr double   TILT_RICH_MAX_DEG = 90.0;

constexpr uint32_t dutyDaUs(uint32_t us) {
  return (us * 65536UL + PERIODO_US / 2) / PERIODO_US;
}
constexpr bool scaduto(uint32_t ora, uint32_t inizio, uint32_t durata) {
  return uint32_t(ora - inizio) >= durata;
}

constexpr bool costantiOk(uint8_t i) {
  return MIN_US[i] > 0 && MIN_US[i] <= NEUTRO_US[i] && NEUTRO_US[i] <= MAX_US[i] &&
         MAX_US[i] < int32_t(PERIODO_US) && (VERSO[i] == 1 || VERSO[i] == -1) &&
         US_PER_GRADO[i] > 0.0;
}
static_assert(costantiOk(0) && costantiOk(1), "Costanti servo incoerenti (MIN<=NEUTRO<=MAX<20000, VERSO=+-1)");
static_assert(GPIO_SERVO[0] != GPIO_SERVO[1], "GPIO dei due servi uguali");
static_assert(sizeof("TEL arm=1 modo=T rich=-2147483648.00,-2147483648.00 us=-2147483648,-2147483648 "
                     "th=-9999.99,-9999.99 clip_us=0 clip_tilt=0 irr=0 wd=0") < RIGA_OUT_MAX,
              "Riga TEL oltre il buffer di uscita");
static_assert(RAMPA_US_PER_PASSO > 0, "RAMPA_US_PER_PASSO deve essere > 0");
static_assert(TILT_MAX_DEG > 0.0, "TILT_MAX_DEG deve essere > 0");
static_assert(WATCHDOG_MS > 0, "WATCHDOG_MS deve essere > 0");
static_assert(dutyDaUs(1000) == 3277 && dutyDaUs(1400) == 4588 && dutyDaUs(1500) == 4915 &&
              dutyDaUs(1600) == 5243 && dutyDaUs(2000) == 6554,
              "Conversione PWM 50 Hz / 16 bit errata");
static_assert(!scaduto(499, 0, 500) && scaduto(500, 0, 500) && scaduto(499, UINT32_MAX, 500),
              "Timeout o rollover errato");

// ---------------------------------------------------------------------------
// AUTOVERIFICA IK: tabella di controllo [gradi] (Contract B v1.0)
// ---------------------------------------------------------------------------
struct RigaIK {
  double roll, pitch;
  bool raggiungibile;
  double theta0, theta1;
};
constexpr RigaIK TABELLA_IK[] = {
  {  0.0,  0.0, true,   0.0000,   0.0000},
  {  6.0,  0.0, true,  -0.1935,  31.1851},
  {  0.0,  6.0, true, -30.6623,  -0.0448},
  {  6.0,  6.0, true, -30.8720,  31.3394},
  { -6.0, -6.0, true,  30.6340, -31.4897},
  { 20.0,  0.0, false,  0.0000,   0.0000},
};
constexpr double TOLLERANZA_IK_DEG = 0.01;

// ---------------------------------------------------------------------------
// CINEMATICA E FUNZIONI PURE
// ---------------------------------------------------------------------------

bool cinematicaInversa(double rollDeg, double pitchDeg, double thetaDeg[2]) {
  const double al = rollDeg * DEG_TO_RAD, be = pitchDeg * DEG_TO_RAD;
  const double ca = cos(al), sa = sin(al), cb = cos(be), sb = sin(be);
  // R = Ry(pitch) * Rx(roll)
  const double R[3][3] = {{cb, sb * sa, sb * ca},
                          {0.0, ca, -sa},
                          {-sb, cb * sa, cb * ca}};
  const double C[3] = {DIST_ASSI_MM * sb, 0.0, Z_ASSE_INF_MM + DIST_ASSI_MM * cb};
  for (uint8_t i = 0; i < 2; i++) {
    const double u[3] = {i == 0 ? 1.0 : 0.0, i == 1 ? 1.0 : 0.0, 0.0};
    const double v[3] = {R_ATTACCO_MM * u[0], R_ATTACCO_MM * u[1], Z_ATTACCO_MM};
    double d[3];  // delta = B - S
    for (uint8_t k = 0; k < 3; k++) {
      const double B = C[k] + R[k][0] * v[0] + R[k][1] * v[1] + R[k][2] * v[2];
      const double S = (k == 2) ? Z_ALBERO_MM : R_ALBERO_MM * u[k];
      d[k] = B - S;
    }
    const double a = 2.0 * BRACCETTO_MM * (d[0] * u[0] + d[1] * u[1]);
    const double b = 2.0 * BRACCETTO_MM * d[2];
    const double c = d[0] * d[0] + d[1] * d[1] + d[2] * d[2] +
                     BRACCETTO_MM * BRACCETTO_MM - ASTA_MM * ASTA_MM;
    const double m = sqrt(a * a + b * b);
    if (fabs(c) > m) return false;
    thetaDeg[i] = (atan2(b, a) - acos(c / m)) * RAD_TO_DEG;
  }
  return true;
}

int32_t gradiAUs(uint8_t i, double thetaDeg) {
  return (int32_t)lround(NEUTRO_US[i] + VERSO[i] * US_PER_GRADO[i] * thetaDeg);
}

int32_t limitaUs(uint8_t i, int32_t us, bool &tagliato) {
  if (us < MIN_US[i]) { tagliato = true; return MIN_US[i]; }
  if (us > MAX_US[i]) { tagliato = true; return MAX_US[i]; }
  return us;
}

int32_t rampa(int32_t attuale, int32_t bersaglio, int32_t passo) {
  const int32_t delta = bersaglio - attuale;
  if (delta > passo) return attuale + passo;
  if (delta < -passo) return attuale - passo;
  return bersaglio;
}

void riga(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void riga(const char *fmt, ...) {
  char buf[RIGA_OUT_MAX];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.println(buf);
}

bool autoverificaIK() {
  for (const RigaIK &r : TABELLA_IK) {
    double th[2] = {0.0, 0.0};
    const bool ok = cinematicaInversa(r.roll, r.pitch, th);
    if (ok != r.raggiungibile) {
      riga("IK FAIL %.2f,%.2f servo=-1 atteso=%.4f ottenuto=%.4f", r.roll, r.pitch,
           r.raggiungibile ? 1.0 : 0.0, ok ? 1.0 : 0.0);
      return false;
    }
    if (!ok) continue;
    const double attesi[2] = {r.theta0, r.theta1};
    for (uint8_t i = 0; i < 2; i++) {
      if (fabs(th[i] - attesi[i]) > TOLLERANZA_IK_DEG) {
        riga("IK FAIL %.2f,%.2f servo=%u atteso=%.4f ottenuto=%.4f", r.roll, r.pitch,
             (unsigned)i, attesi[i], th[i]);
        return false;
      }
    }
  }
  Serial.println("IK ok");
  return true;
}

// ---------------------------------------------------------------------------
// STATO
// ---------------------------------------------------------------------------
bool abilitato = false;          // false = FERMO
bool ikOk = false;               // esito autoverifica IK
int32_t applicato[2] = {0, 0};   // us attuali sul canale LEDC
int32_t bersaglio[2] = {0, 0};   // us bersaglio (usato anche dal watchdog)
char modo = 'N';                 // N = nessuno, S = servo, T = inclinazione
double rich[2] = {0.0, 0.0};     // valori dell'ultimo comando accettato
double th[2] = {0.0, 0.0};       // angoli servo (solo modo T)
bool clipUs = false, clipTilt = false, irr = false, wd = false;
uint32_t ultimoCmdMs = 0, ultimoPassoMs = 0, ultimaTelMs = 0;

char bufRiga[RIGA_MAX + 1];
size_t lenRiga = 0;
bool sovraccarico = false;       // riga troppo lunga: scarta fino a \n

// Aggiorna LEDC in modo non bloccante (ESP-IDF), scrivendo solo se il valore cambia o forza=true.
bool scriviPwm(uint8_t i, int32_t us, bool forza = false) {
  if (!forza && us == applicato[i]) return true;
  const uint32_t duty = dutyDaUs((uint32_t)us);
  if (ledc_set_duty(LEDC_MODE, LEDC_CH[i], duty) != ESP_OK) return false;
  if (ledc_update_duty(LEDC_MODE, LEDC_CH[i]) != ESP_OK) return false;
  applicato[i] = us;
  return true;
}

// Stacca il PWM LEDC e porta i GPIO a LOW.
bool ferma() {
  bool ok = true;
  if (abilitato) {
    for (uint8_t i = 0; i < 2; i++) {
      ok = (ledc_stop(LEDC_MODE, LEDC_CH[i], 0) == ESP_OK) && ok;
    }
  }
  abilitato = false;
  for (uint8_t i = 0; i < 2; i++) {
    gpio_reset_pin((gpio_num_t)GPIO_SERVO[i]);
    pinMode(GPIO_SERVO[i], OUTPUT);
    digitalWrite(GPIO_SERVO[i], LOW);
  }
  return ok;
}

void errLedc() {
  ferma();
  Serial.println("ERR LEDC");
}

void stampaCfg() {
  riga("CFG ver=%s gpio=%u,%u neutro=%ld,%ld min=%ld,%ld max=%ld,%ld uspg=%.2f,%.2f "
       "verso=%d,%d tilt_max=%.2f rampa=%ld wd_ms=%lu tarato=%d ik_ok=%d",
       VERSIONE_FW, (unsigned)GPIO_SERVO[0], (unsigned)GPIO_SERVO[1],
       (long)NEUTRO_US[0], (long)NEUTRO_US[1], (long)MIN_US[0], (long)MIN_US[1],
       (long)MAX_US[0], (long)MAX_US[1], US_PER_GRADO[0], US_PER_GRADO[1],
       (int)VERSO[0], (int)VERSO[1], TILT_MAX_DEG, (long)RAMPA_US_PER_PASSO,
       (unsigned long)WATCHDOG_MS, TARATURA_MISURATA ? 1 : 0, ikOk ? 1 : 0);
}

void stampaTel() {
  char thTxt[32] = "-";
  if (modo == 'T') snprintf(thTxt, sizeof(thTxt), "%.2f,%.2f", th[0], th[1]);
  riga("TEL arm=1 modo=%c rich=%.2f,%.2f us=%ld,%ld th=%s clip_us=%d clip_tilt=%d irr=%d wd=%d",
       modo, rich[0], rich[1], (long)applicato[0], (long)applicato[1], thTxt,
       clipUs ? 1 : 0, clipTilt ? 1 : 0, irr ? 1 : 0, wd ? 1 : 0);
}

// ---------------------------------------------------------------------------
// COMANDI
// ---------------------------------------------------------------------------
void abilita() {
  if (abilitato) {            // gia' abilitato: nessun cambiamento
    Serial.println("OK A");
    return;
  }

  ledc_timer_config_t timer_cfg = {};
  timer_cfg.speed_mode = LEDC_MODE;
  timer_cfg.duty_resolution = (ledc_timer_bit_t)RISOLUZIONE_BIT;
  timer_cfg.timer_num = LEDC_TIMER;
  timer_cfg.freq_hz = FREQUENZA_HZ;
  timer_cfg.clk_cfg = LEDC_AUTO_CLK;
  if (ledc_timer_config(&timer_cfg) != ESP_OK) {
    errLedc();
    return;
  }

  for (uint8_t i = 0; i < 2; i++) {
    ledc_channel_config_t ch_cfg = {};
    ch_cfg.gpio_num = GPIO_SERVO[i];
    ch_cfg.speed_mode = LEDC_MODE;
    ch_cfg.channel = LEDC_CH[i];
    ch_cfg.intr_type = LEDC_INTR_DISABLE;
    ch_cfg.timer_sel = LEDC_TIMER;
    ch_cfg.duty = dutyDaUs((uint32_t)NEUTRO_US[i]);
    ch_cfg.hpoint = 0;
    if (ledc_channel_config(&ch_cfg) != ESP_OK) {
      if (i == 1) ledc_stop(LEDC_MODE, LEDC_CH[0], 0);
      errLedc();
      return;
    }
  }

  abilitato = true;
  for (uint8_t i = 0; i < 2; i++) {
    applicato[i] = bersaglio[i] = NEUTRO_US[i];
    if (!scriviPwm(i, NEUTRO_US[i], true)) {
      errLedc();
      return;
    }
  }

  modo = 'N';
  rich[0] = rich[1] = 0.0;
  th[0] = th[1] = 0.0;
  clipUs = clipTilt = irr = wd = false;
  const uint32_t ora = millis();
  ultimoCmdMs = ora;                   // il watchdog riparte
  ultimoPassoMs = ora;
  ultimaTelMs = ora;
  Serial.println("OK A");
}

bool soloCaratteri(const char *t, const char *ammessi) {
  return t[0] != '\0' && strspn(t, ammessi) == strlen(t);
}
bool leggiInt(const char *t, int32_t &v) {
  if (!soloCaratteri(t, "0123456789+-")) return false;
  char *fine;
  errno = 0;
  const long x = strtol(t, &fine, 10);
  if (*fine != '\0' || errno == ERANGE) return false;
  v = (int32_t)x;
  return true;
}
bool leggiDouble(const char *t, double &v) {
  if (!soloCaratteri(t, "0123456789+-.eE")) return false;
  char *fine;
  errno = 0;
  const double x = strtod(t, &fine);
  if (*fine != '\0' || errno == ERANGE || !isfinite(x)) return false;
  v = x;
  return true;
}
bool leggiSeq(const char *t, uint32_t &v) {
  if (!soloCaratteri(t, "0123456789")) return false;
  char *fine;
  errno = 0;
  const unsigned long x = strtoul(t, &fine, 10);
  if (*fine != '\0' || errno == ERANGE) return false;
  v = (uint32_t)x;
  return true;
}

// S <us0> <us1> [seq]  /  T <roll> <pitch> [seq]; tok[0] e' la lettera, n i token.
void comandoSeT(bool inclinazione, char *tok[], int n) {
  double a[2] = {0.0, 0.0};
  uint32_t seq = 0;
  const bool conSeq = (n == 4);
  for (uint8_t i = 0; i < 2; i++) {
    int32_t iv = 0;
    const bool ok = inclinazione ? leggiDouble(tok[1 + i], a[i])
                                 : (leggiInt(tok[1 + i], iv) && ((a[i] = iv), true));
    if (!ok || (inclinazione && fabs(a[i]) > TILT_RICH_MAX_DEG)) {
      Serial.println("ERR SINTASSI");
      return;
    }
  }
  if (conSeq && !leggiSeq(tok[3], seq)) { Serial.println("ERR SINTASSI"); return; }

  if (!abilitato) { Serial.println("ERR FERMO"); return; }
  if (inclinazione && (!TARATURA_MISURATA || !ikOk)) { Serial.println("ERR NOCAL"); return; }

  int32_t nuovo[2];
  double thNuovo[2] = {0.0, 0.0};
  bool tagliatoUs = false, tagliatoTilt = false;
  if (inclinazione) {
    double rp[2];
    for (uint8_t i = 0; i < 2; i++) {
      rp[i] = a[i];
      if (rp[i] > TILT_MAX_DEG) { rp[i] = TILT_MAX_DEG; tagliatoTilt = true; }
      if (rp[i] < -TILT_MAX_DEG) { rp[i] = -TILT_MAX_DEG; tagliatoTilt = true; }
    }
    if (!cinematicaInversa(rp[0], rp[1], thNuovo)) {
      irr = true;
      clipTilt = tagliatoTilt;
      clipUs = false;
      Serial.println("ERR IRR");
      return;
    }
    for (uint8_t i = 0; i < 2; i++) nuovo[i] = limitaUs(i, gradiAUs(i, thNuovo[i]), tagliatoUs);
  } else {
    for (uint8_t i = 0; i < 2; i++) nuovo[i] = limitaUs(i, (int32_t)a[i], tagliatoUs);
  }

  // Salto diretto immediato sia in S sia in T (massima reattivita' PID, zero stiction da micro-passi)
  if (!(scriviPwm(0, nuovo[0]) && scriviPwm(1, nuovo[1]))) {
    errLedc();
    return;
  }

  for (uint8_t i = 0; i < 2; i++) {
    bersaglio[i] = nuovo[i];
    rich[i] = a[i];
    th[i] = thNuovo[i];
  }
  modo = inclinazione ? 'T' : 'S';
  clipUs = tagliatoUs;
  clipTilt = tagliatoTilt;
  irr = false;
  wd = false;
  ultimoCmdMs = millis();

  if (conSeq) {
    riga("ACK %lu %lu", (unsigned long)seq, (unsigned long)millis());
  }
}

void eseguiRiga(char *testo) {
  char *tok[4];
  int n = 0;
  char *salva;
  for (char *t = strtok_r(testo, " \t", &salva); t; t = strtok_r(nullptr, " \t", &salva)) {
    if (n < 4) tok[n] = t;
    n++;
  }
  if (n == 0) return;
  if (n > 4 || tok[0][1] != '\0') { Serial.println("ERR SINTASSI"); return; }
  switch (tolower((unsigned char)tok[0][0])) {
    case '?': if (n == 1) stampaCfg(); else Serial.println("ERR SINTASSI"); break;
    case 'a': if (n == 1) abilita(); else Serial.println("ERR SINTASSI"); break;
    case 'p':
      if (n != 1) { Serial.println("ERR SINTASSI"); break; }
      if (ferma()) Serial.println("OK P"); else Serial.println("ERR LEDC");
      break;
    case 's': case 't':
      if (n < 3) { Serial.println("ERR SINTASSI"); break; }
      comandoSeT(tolower((unsigned char)tok[0][0]) == 't', tok, n);
      break;
    default: Serial.println("ERR SINTASSI");
  }
}

void leggiSeriale() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (sovraccarico) Serial.println("ERR LUNGA");
      else if (lenRiga > 0) { bufRiga[lenRiga] = '\0'; eseguiRiga(bufRiga); }
      lenRiga = 0;
      sovraccarico = false;
    } else if (!sovraccarico) {
      if (lenRiga < RIGA_MAX) bufRiga[lenRiga++] = c;
      else sovraccarico = true;
    }
  }
}

// ---------------------------------------------------------------------------
// CICLO
// ---------------------------------------------------------------------------
void setup() {
  ferma();
  Serial.begin(115200);
  Serial.println("READY Labirinto_ESP32 " VERSIONE_FW);
  ikOk = autoverificaIK();
  stampaCfg();
}

void loop() {
  leggiSeriale();
  if (!abilitato) return;
  const uint32_t ora = millis();

  if (!wd && scaduto(ora, ultimoCmdMs, WATCHDOG_MS)) {
    for (uint8_t i = 0; i < 2; i++) bersaglio[i] = NEUTRO_US[i];
    wd = true;
    ultimoPassoMs = ora - PASSO_MS;   // primo passo di rientro dolce subito
    Serial.println("WD");
  }

  // Rampa dolce attiva SOLO durante il rientro di sicurezza watchdog
  if (wd && scaduto(ora, ultimoPassoMs, PASSO_MS)) {
    ultimoPassoMs = ora;
    bool ok = true;
    for (uint8_t i = 0; i < 2; i++) {
      const int32_t prox = rampa(applicato[i], bersaglio[i], RAMPA_US_PER_PASSO);
      ok = scriviPwm(i, prox) && ok;
    }
    if (!ok) { errLedc(); return; }
  }

  if (scaduto(ora, ultimaTelMs, TEL_MS)) {
    ultimaTelMs = ora;
    stampaTel();
  }
}
