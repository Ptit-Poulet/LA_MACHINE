// ============================================================
//  TEST ENTRÉES MANETTE DX8e + RÉCEPTEUR AR8020T  (ESP32)
//
//  2 modes (réglage DISCOVER) :
//
//  DISCOVER = true  -> MODE DÉCOUVERTE
//    Lit les 8 voies du récepteur. À chaque fois qu'une voie bouge,
//    affiche son numéro. Bouge UNE commande à la fois (stick, A, B, C,
//    D, knob...) et note quelle voie réagit.
//
//  DISCOVER = false -> MODE TEST
//    Utilise le mapping (M_xxx plus bas) et n'affiche que les changements.
//
//  CÂBLAGE (signal -> GPIO ESP32) + GND commun obligatoire :
//    Sortie 1 -> GPIO 4      Sortie 5 -> GPIO 23
//    Sortie 2 -> GPIO 21     Sortie 6 -> GPIO 36 (VP)
//    Sortie 3 -> GPIO 22     Sortie 7 -> GPIO 39 (VN)
//    Sortie 4 -> GPIO 14     Sortie 8 -> GPIO 5  
// ============================================================
 
const bool DISCOVER = false;      // true = découverte, false = test
 
// ---------------- CÂBLAGE ----------------
const int     NCH = 8;
const uint8_t PINS[NCH] = {5, 17, 22, 4, 16, 36, 39, 5};

// ---------------- MAPPING DX8e / AR8020T ----------------
// Numéro de voie : 0 = sortie 1 ... 7 = sortie 8
const uint8_t M_THRO     = 0;  // Joystick gauche Y
const uint8_t M_AILE     = 1;  // Joystick droite X
const uint8_t M_ELEV     = 2;  // Joystick droite Y
const uint8_t M_RUDD     = 3;  // Joystick gauche X

const uint8_t M_SWITCH_C = 4;  // Toggle C (3 positions)
const uint8_t M_KNOB     = 7;  // Knob (voie 8)

// Commandes supplémentaires disponibles
const uint8_t M_SWITCH_D = 5;  // Toggle D (3 positions)
const uint8_t M_SWITCH_F = 6;  // Toggle F (3 positions)
 
// ---------------- RÉGLAGES ----------------
const float    HALF_RANGE     = 400.0;   // 1100..1900 µs, centre 1500
const float    DEADZONE       = 0.08;    // 8 % de zone morte
const uint16_t SW_THRESHOLD   = 1500;    // seuil interrupteur A
const bool     SW_ACTIVE_HIGH = true;    // true : A=1 -> impulsion > 1500
const unsigned long FAILSAFE_MS = 500;
 
// Inversions (appliquées selon la fonction, pas selon la voie)
const bool INV_THRO = false;
const bool INV_AILE = false;   // rotation des roues (était correct)
const bool INV_RUDD = false;
const bool INV_ELEV = false;
const bool INV_KNOB = false;
const bool ARM_INV_Y = true;   // en mode bras, Y était inversé
 
const bool PRINT_RAW = true;
const int  CHANGE_PCT = 2;
const unsigned long READ_MS      = 20;
const unsigned long MIN_PRINT_MS = 100;
const int  DISCOVER_US = 100;   // variation (µs) pour signaler une voie
 
// ---------------- LECTURE PWM ----------------
struct PwmIn {
  uint8_t pin;
  volatile uint32_t rise;
  volatile uint16_t width;
  volatile uint32_t lastUpdate;
};
PwmIn pwmIn[NCH];
 
void IRAM_ATTR onPwm(void* arg) {
  PwmIn* p = (PwmIn*)arg;
  if (digitalRead(p->pin)) {
    p->rise = micros();
  } else {
    uint32_t w = micros() - p->rise;
    if (w > 800 && w < 2200) {
      p->width = w;
      p->lastUpdate = millis();
    }
  }
}
 
int stickPct(uint16_t us, bool invert) {
  float x = ((int)us - 1500) / HALF_RANGE;
  x = constrain(x, -1.0, 1.0);
  if (fabs(x) < DEADZONE) return 0;
  float s = (x > 0) ? 1.0 : -1.0;
  x = s * (fabs(x) - DEADZONE) / (1.0 - DEADZONE);
  if (invert) x = -x;
  return (int)round(x * 100);
}
 
int knobPct(uint16_t us, bool invert) {
  float x = ((int)us - 1100) / (2.0 * HALF_RANGE);
  x = constrain(x, 0.0, 1.0);
  if (invert) x = 1.0 - x;
  return (int)round(x * 100);
}
 
// ---------------- DÉTECTION DE CHANGEMENT (mode test) ----------------
#define NVAL 5         // 0 THRO, 1 AILE, 2 ELEV, 3 RUDD, 4 KNOB
int  shown[NVAL];
bool shownMode = false;
bool firstPrint = true;
uint8_t lastLostMask = 0;
 
bool hasChanged(const int cur[NVAL], bool mode) {
  if (firstPrint || mode != shownMode) return true;
  for (int i = 0; i < NVAL; i++) {
    int d = abs(cur[i] - shown[i]);
    if (d >= CHANGE_PCT) return true;
    if (i < 4 && d > 0 && (cur[i] == 0 || shown[i] == 0)) return true;
  }
  return false;
}
 
void setup() {
  Serial.begin(115200);
  for (int i = 0; i < NCH; i++) {
    pwmIn[i].pin = PINS[i];
    pwmIn[i].width = 1500;
    pwmIn[i].lastUpdate = 0;
    pinMode(PINS[i], INPUT);
    attachInterruptArg(PINS[i], onPwm, &pwmIn[i], CHANGE);
  }
  Serial.println(DISCOVER ? "=== MODE DECOUVERTE : bouge une commande a la fois ==="
                          : "=== MODE TEST MANETTE DX8e / AR8020T ===");
}
 
// ---------------- MODE DÉCOUVERTE ----------------
void discoverLoop(const uint16_t v[NCH], const bool fresh[NCH]) {
  static uint16_t ref[NCH];
  static bool have[NCH];
  for (int i = 0; i < NCH; i++) {
    if (!fresh[i]) continue;
    if (!have[i]) {                       // première fois qu'on voit cette voie
      have[i] = true;
      ref[i] = v[i];
      Serial.printf("Voie %d (sortie %d, GPIO %u) detectee : %u us\n",
                    i + 1, i + 1, PINS[i], v[i]);
    } else if (abs((int)v[i] - (int)ref[i]) >= DISCOVER_US) {
      Serial.printf(">>> VOIE %d (sortie %d) : %u -> %u us\n",
                    i + 1, i + 1, ref[i], v[i]);
      ref[i] = v[i];
    }
  }
}
 
void loop() {
  static unsigned long lastRead = 0, lastPrint = 0;
  unsigned long now = millis();
  if (now - lastRead < READ_MS) return;
  lastRead = now;
 
  uint16_t v[NCH];
  bool fresh[NCH];
  noInterrupts();
  for (int i = 0; i < NCH; i++) {
    v[i] = pwmIn[i].width;
    fresh[i] = (now - pwmIn[i].lastUpdate) <= FAILSAFE_MS;
  }
  interrupts();
 
  if (DISCOVER) { discoverLoop(v, fresh); return; }
 
  // --- Mode test : on ne surveille que les voies mappées ---
  const uint8_t used[6] = {M_THRO, M_AILE, M_ELEV, M_RUDD, M_SWITCH_C, M_KNOB};
  uint8_t lostMask = 0;
  for (int k = 0; k < 6; k++) if (!fresh[used[k]]) lostMask |= (1 << used[k]);
 
  if (lostMask != lastLostMask) {
    if (lostMask) {
      Serial.print("SIGNAL PERDU sur voie(s) :");
      for (int i = 0; i < NCH; i++)
        if (lostMask & (1 << i)) { Serial.print(' '); Serial.print(i + 1); }
      Serial.println();
    } else {
      Serial.println("SIGNAL OK : toutes les voies recues");
      firstPrint = true;
    }
    lastLostMask = lostMask;
  }
  if (lostMask) return;
 
  uint16_t sw = v[M_SWITCH_C];
  bool armMode = SW_ACTIVE_HIGH ? (sw > SW_THRESHOLD) : (sw < SW_THRESHOLD);
 
  int cur[NVAL];
  cur[0] = stickPct(v[M_THRO], INV_THRO);
  cur[1] = stickPct(v[M_AILE], INV_AILE);
  cur[2] = stickPct(v[M_ELEV], INV_ELEV);
  cur[3] = stickPct(v[M_RUDD], INV_RUDD);
  cur[4] = knobPct (v[M_KNOB], INV_KNOB);
 
  if (!hasChanged(cur, armMode)) return;
  if (!firstPrint && now - lastPrint < MIN_PRINT_MS) return;
 
  lastPrint = now;
  firstPrint = false;
  shownMode = armMode;
  for (int i = 0; i < NVAL; i++) shown[i] = cur[i];
 
  if (PRINT_RAW) {
    Serial.printf("RAW us | THRO:%4u AILE:%4u ELEV:%4u RUDD:%4u A:%4u KNOB:%4u\n",
                  v[M_THRO], v[M_AILE], v[M_ELEV], v[M_RUDD], sw, v[M_KNOB]);
  }
  if (!armMode) {
    Serial.printf("[A=0 ROUES] AV/AR:%+4d  LATERAL:%+4d  ROTATION:%+4d\n",
                  cur[0], cur[3], cur[1]);
  } else {
    int y = ARM_INV_Y ? -cur[1] : cur[1];
    Serial.printf("[A=1 BRAS ] X(portee):%+4d  Y(lateral):%+4d  Z(hauteur):%+4d  KNOB:%3d%%\n",
                  cur[2], y, cur[0], cur[4]);
  }
  Serial.println();
}
 