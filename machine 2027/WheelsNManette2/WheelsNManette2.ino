
#include <Arduino.h>
#include<esp_system.h>
#include <math.h>
#include <Wire.h>
#include <Adafruit_MCP23017.h>

// ============================================================
// ROBOT MECANUM 4 ROUES - SPEKTRUM DX8e
// RECEPTEUR AR8020T - ESP32
//
// TOGGLE C (VOIE 5) :
// Position 1 = ROUES ARRETEES
// Position 2 = ROUES ACTIVEES
// Position 3 = ROUES ARRETEES
//
// COMMANDES :
// Joystick gauche Y = AVANT / ARRIERE
// Joystick gauche X = GAUCHE / DROITE
// Joystick droit X  = ROTATION GAUCHE / DROITE
// ============================================================

Adafruit_MCP23017 mcp;       

#define I2C_SDA 21
#define I2C_SCL 22
#define LED_PIN 2
// ------------------------------------------------------------
// REGLAGES MANETTE
// ------------------------------------------------------------

// GPIO ESP32 relies aux sorties du recepteur
const uint8_t PWM_PINS[4] = {
  5, 17, 4, 16
};

// Mapping des entrees
#define IN_FORWARD  0   // Voie 1 - GPIO 5  - Joystick gauche Y
#define IN_TURN     1   // Voie 2 - GPIO 17 - Joystick droit X
#define IN_SWITCH   2   // Voie 5 - GPIO 4 - Toggle C
#define IN_STRAFE   3   // Voie 4 - GPIO 16 - Joystick gauche X

// Calibration joystick
const float STICK_HALF_RANGE = 400.0;
const float DEADZONE = 0.08;

// Toggle C : position 2 = activation
const uint16_t SWITCH_CENTER_US = 1500;
const uint16_t SWITCH_TOLERANCE_US = 200;

// Inversions
const bool INV_FORWARD = false;
const bool INV_STRAFE  = true;
const bool INV_TURN    = true;

// Securite signal
const unsigned long FAILSAFE_MS = 500;

// Affichage debug
const bool DEBUG_INPUTS = true;


// ------------------------------------------------------------
// REGLAGES MOTEURS
// ------------------------------------------------------------

const int PWM_FREQ = 20000;
const int PWM_RES = 8;

const float PULSES_REV = 9.0 * 30.0;
const float MAX_RPM = 150;

const float KP = 0.4;
const float KI = 0.8;
const float FF = 1.2;

// true = boucle ouverte
// false = regulation PI avec retour FG
const bool OPEN_LOOP = true;


// ------------------------------------------------------------
// ROUES
// ------------------------------------------------------------

struct Wheel {

  const char* name;

  uint8_t pwmPin;
  uint8_t dirPin;
  // uint8_t fgPin;

  bool invert;

  volatile uint32_t pulses;

  float target;
  float rpm;
  float integral;

  bool fwd;
  bool reversing;

  unsigned long revStart;
};


Wheel wheels[4] = {
  // name  PWM  DIR(MCP)   invert
  {"FL",   25,  0,         false, 0, 0, 0, 0, true, false, 0},
  {"BL",   27,  1,         false, 0, 0, 0, 0, true, false, 0},
  {"FR",   32,  2,         true,  0, 0, 0, 0, true, false, 0},
  {"_BR",  14,  3,         true,  0, 0, 0, 0, true, false, 0}

};

enum {
  FL,
  BL,
  FR,
  _BR
};


// ------------------------------------------------------------
// LECTURE PWM RECEPTEUR
// ------------------------------------------------------------

struct PwmIn {

  uint8_t pin;

  volatile uint32_t rise;
  volatile uint16_t width;
  volatile uint32_t lastUpdate;

};

PwmIn pwmIn[4];


// ------------------------------------------------------------
// INTERRUPTIONS
// ------------------------------------------------------------

// Lecture PWM recepteur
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


// Lecture encodeurs FG
void IRAM_ATTR onFG(void* arg) {

  ((Wheel*)arg)->pulses++;

}


// ------------------------------------------------------------
// VARIABLES TEMPORELLES
// ------------------------------------------------------------

unsigned long lastCtrlMs = 0;
unsigned long lastMs = 0;
unsigned long lastPrintMs = 0;


// ------------------------------------------------------------
// FONCTIONS MOTEURS
// ------------------------------------------------------------

// Puissance moteur : 0 a 255
// PWM inverse : niveau BAS = moteur allume

void setDuty(Wheel& w, int duty) {

  duty = constrain(duty, 0, 255);

  ledcWrite(w.pwmPin, 255 - duty);

}


// Direction moteur
// Avec l'extender
void writeDir(Wheel& w, bool fwd) {

  bool level = fwd ? w.invert : !w.invert;

  mcp.digitalWrite(w.dirPin, level ? HIGH : LOW);

}


// ------------------------------------------------------------
// MELANGEUR MECANUM
// ------------------------------------------------------------

// vx = avant / arriere
// vy = strafe droite / gauche
// wz = rotation droite / gauche

void drive(float vx, float vy, float wz) {

  float s[4];

  s[FL] = vx + vy + wz;
  s[FR] = vx - vy - wz;
  s[BL] = vx - vy + wz;
  s[_BR] = vx + vy - wz;

  // Normalisation
  float m = 1;

  for (int i = 0; i < 4; i++) {

    if (fabs(s[i]) > m) {
      m = fabs(s[i]);
    }

  }

  for (int i = 0; i < 4; i++) {

    wheels[i].target = (s[i] / m) * MAX_RPM;

  }

}


// ------------------------------------------------------------
// CONVERSION JOYSTICK
// ------------------------------------------------------------

float stick(uint16_t us, bool invert) {

  float x = ((int)us - 1500) / STICK_HALF_RANGE;

  x = constrain(x, -1.0, 1.0);

  if (fabs(x) < DEADZONE) {
    return 0;
  }

  float sign = (x > 0) ? 1.0 : -1.0;

  x = sign * (fabs(x) - DEADZONE) / (1.0 - DEADZONE);

  return invert ? -x : x;

}

void blink(int n, int ms) {
  for (int i = 0; i < n; i++) {
    digitalWrite(LED_PIN, HIGH); delay(ms);
    digitalWrite(LED_PIN, LOW);  delay(ms);
  }
}


// ------------------------------------------------------------
// SETUP
// ------------------------------------------------------------


void setup() {

  // 1) MOTEURS COUPÉS EN TOUT PREMIER
  for (auto& w : wheels) {
    ledcAttach(w.pwmPin, PWM_FREQ, PWM_RES);
    setDuty(w, 0);
  }
 
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);

  // 2) Diagnostic : l'ESP a-t-il redémarré à cause d'une chute de tension ?
  if (esp_reset_reason() == ESP_RST_BROWNOUT) {
    blink(3, 500);   // 3 clignotements lents = brownout
  }
 
  delay(300);        // laisse l'alim et le MCP se stabiliser

  // 3) Attente du MCP23017, 2 s maximum
  Wire.begin(I2C_SDA, I2C_SCL);
  bool mcpOk = false;
  for (int i = 0; i < 20 && !mcpOk; i++) {
    Wire.beginTransmission(0x20);
    mcpOk = (Wire.endTransmission() == 0);
    if (!mcpOk) delay(100);
  }
  if (!mcpOk) {
    while (true) blink(1, 100);   // clignotement rapide permanent = MCP introuvable
  }
 
  mcp.begin();
  for (int i = 0; i < 4; i++) mcp.pinMode(i, OUTPUT);

  // 4) Moteurs : direction + encodeurs
  for (auto& w : wheels) {
    writeDir(w, true);
  }

  // Initialisation recepteur
  for (int i = 0; i < 4; i++) {

    pwmIn[i].pin = PWM_PINS[i];
    pwmIn[i].width = 1500;
    pwmIn[i].lastUpdate = 0;
    pwmIn[i].rise = 0;

    pinMode(PWM_PINS[i], INPUT);

    attachInterruptArg(PWM_PINS[i], onPwm, &pwmIn[i], CHANGE);
  }

  Serial.println();
  Serial.println("================================");
  Serial.println(" ROBOT MECANUM DX8e / AR8020T");
  Serial.println("================================");
  Serial.println("Toggle C position 2 = ROUES ON");
  Serial.println("Toggle C position 1 = ROUES OFF");
  Serial.println("Toggle C position 3 = ROUES OFF");
  Serial.println("En attente du signal...");
  Serial.println();

  blink(2, 150);   // 2 clignotements courts = setup terminé OK

}


// ------------------------------------------------------------
// LOOP
// ------------------------------------------------------------

void loop() {


  // ==========================================================
  // 1. LECTURE MANETTE TOUTES LES 20 MS
  // ==========================================================

  if (millis() - lastCtrlMs >= 20) {

    lastCtrlMs = millis();

    uint16_t v[4];

    bool ok = true;

    unsigned long nowMs = millis();

    noInterrupts();

    for (int i = 0; i < 4; i++) {

      v[i] = pwmIn[i].width;

      if (nowMs - pwmIn[i].lastUpdate > FAILSAFE_MS) {
        ok = false;
      }

    }

    interrupts();


    // ========================================================
    // 2. DETECTION TOGGLE C
    // ========================================================

    // Seule la position centrale autorise les roues

    bool wheelsEnabled =
      (v[IN_SWITCH] >= SWITCH_CENTER_US - SWITCH_TOLERANCE_US) &&
      (v[IN_SWITCH] <= SWITCH_CENTER_US + SWITCH_TOLERANCE_US);


    // ========================================================
    // 3. CONTROLE DES ROUES
    // ========================================================

    if (ok && wheelsEnabled) {

      // Joystick gauche Y : avant / arriere
      float vx = stick(
        v[IN_FORWARD],
        INV_FORWARD
      );

      // Joystick gauche X : gauche / droite
      float vy = stick(
        v[IN_STRAFE],
        INV_STRAFE
      );

      // Joystick droit X : rotation
      float wz = stick(
        v[IN_TURN],
        INV_TURN
      );

      drive(vx, vy, wz);

    } else {

      // Toggle C desactive ou signal perdu
      drive(0, 0, 0);

    }


    // ========================================================
    // 4. AFFICHAGE DEBUG
    // ========================================================

    static unsigned long lastDbg = 0;

    if (DEBUG_INPUTS && millis() - lastDbg >= 200) {

      lastDbg = millis();

      Serial.printf(
        "G-Y:%u G-X:%u D-X:%u TOGGLE-C:%u | %s\n",

        v[IN_FORWARD],
        v[IN_STRAFE],
        v[IN_TURN],
        v[IN_SWITCH],

        !ok ? "SIGNAL PERDU" :
        wheelsEnabled ? "ROUES ACTIVEES" :
        "ROUES ARRETEES"
      );

    }

  }


  // ==========================================================
  // 5. REGULATION MOTEURS TOUTES LES 100 MS
  // ==========================================================

  unsigned long now = millis();

  if (now - lastMs < 100) {
    return;
  }

  float dt = (now - lastMs) / 1000.0;

  lastMs = now;


  for (auto& w : wheels) {

    // Lecture atomique encodeur
    noInterrupts();

    uint32_t p = w.pulses;

    w.pulses = 0;

    interrupts();


    // Calcul RPM
    w.rpm = (p / dt) * 60.0 / PULSES_REV;


    float mag = fabs(w.target);

    bool wantFwd = (w.target >= 0);


    // --------------------------------------------------------
    // CIBLE ZERO : MOTEUR ARRETE
    // --------------------------------------------------------

    if (mag < 1) {

      setDuty(w, 0);

      w.integral = 0;

      w.reversing = false;

      continue;

    }


    // --------------------------------------------------------
    // CHANGEMENT DE DIRECTION
    // --------------------------------------------------------

    if (wantFwd != w.fwd) {

      if (!w.reversing) {

        w.reversing = true;

        w.revStart = now;

      }

      setDuty(w, 0);

      w.integral = 0;

      if (w.rpm < 15 || now - w.revStart > 600) {

        w.fwd = wantFwd;

        writeDir(w, w.fwd);

        w.reversing = false;

      }

      continue;

    }


    // --------------------------------------------------------
    // MODE BOUCLE OUVERTE
    // --------------------------------------------------------

    if (OPEN_LOOP) {

      setDuty(w, (int)(mag * FF));

    }

    // --------------------------------------------------------
    // MODE REGULATION PI
    // --------------------------------------------------------

    else {

      float err = mag - w.rpm;

      w.integral += err * dt;

      w.integral = constrain(
        w.integral,
        -150,
        150
      );

      float out =
        KP * err +
        KI * w.integral +
        mag * FF;

      setDuty(w, (int)out);

    }

  }


  // ==========================================================
  // 6. AFFICHAGE RPM TOUTES LES 500 MS
  // ==========================================================

  if (now - lastPrintMs >= 500) {

    lastPrintMs = now;

    Serial.printf(
      "FL %.0f | BL %.0f | FR %.0f | _BR %.0f RPM\n",

      wheels[FL].rpm,
      wheels[BL].rpm,
      wheels[FR].rpm,
      wheels[_BR].rpm
    );

  }

}
