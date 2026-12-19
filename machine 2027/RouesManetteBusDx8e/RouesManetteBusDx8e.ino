#include <Arduino.h>
#include <esp_system.h>
#include <math.h>
#include <Wire.h>
#include <Adafruit_MCP23017.h>

// ============================================================
// ROBOT MECANUM 4 ROUES - SPEKTRUM DX8e + AR8020T (bus SRXL2)
/
//
// CÂBLAGE (port Bind/Prog/SRXL2 du récepteur) :
//   Signal  -> GPIO 16 (RX) directement
//           |-> GPIO 17 (TX) à travers une résistance (2 kOhm)
//              (les deux GPIO sont reliés au même fil signal)
//   +       -> 5V / VIN de l'ESP32
//   -       -> GND (commun avec l'ESP32)
//
// MCP23017 : VDD sur le 3.3V de l'ESP32 (pas sur le 5V), RESET sur
//            le 3.3V, A0/A1/A2 sur GND (adresse 0x20), pull-ups
//            4,7 kOhm sur SDA et SCL vers le 3.3V.
//
// COMMANDES (DX8e, ordre des canaux Spektrum : TAER) :
//   Stick gauche Y (ch 1) = AVANT / ARRIERE
//   Stick gauche X (ch 4) = STRAFE GAUCHE / DROITE
//   Stick droit  X (ch 2) = ROTATION
//   Toggle C       (ch 5) : position 2 = ROUES ON, 1 et 3 = OFF
//
// DÉMARRAGE : le bus SRXL2 est écouté dès le premier instant,
// même pendant la recherche du MCP23017, pour ne pas rater le
// handshake que le récepteur envoie juste après sa mise sous tension.
// ****** Il alimenter le receveur seulement après que l'Esp le soit (Fix futur à faire)
// ============================================================

Adafruit_MCP23017 mcp;

#define I2C_SDA 21
#define I2C_SCL 22

// ------------------------------------------------------------
// SRXL2
// ------------------------------------------------------------
#define SRXL_RX_PIN 16
#define SRXL_TX_PIN 17

const uint8_t  MY_ID  = 0x30;        // 0x30 = "contrôleur de vol", unité 0
const uint32_t MY_UID = 0x12345678;  // identifiant quelconque

// Index des canaux (0 = canal 1)
#define CH_FORWARD 0
#define CH_TURN    1
#define CH_STRAFE  3
#define CH_SWITCH  4

// Valeurs SRXL2 : 16 bits, centre = 32768.
// Mesuré sur ta DX8e : course complète = +/-21824.
const float STICK_HALF_RANGE = 21824.0;
const float DEADZONE = 0.25;

// Toggle C : position 2 (milieu) = activation
const int SWITCH_TOLERANCE = 5000;

const bool INV_FORWARD = false;
const bool INV_STRAFE  = false;
const bool INV_TURN    = true;

const unsigned long FAILSAFE_MS = 500;

// Bus silencieux depuis plus de ce délai -> on tente de se présenter
const unsigned long BUS_SILENCE_MS = 100;
// Délai entre deux tentatives de présentation
const unsigned long HANDSHAKE_RETRY_MS = 500;

// ------------------------------------------------------------
// AFFICHAGE SÉRIE (seulement lors d'un changement)
// ------------------------------------------------------------
const bool DEBUG_INPUTS  = true;   // canaux + état des roues
const bool DEBUG_RPM     = true;   // vitesses des roues
const bool DEBUG_PACKETS = true;   // paquets non-canaux (handshake...)

// Un canal doit varier d'au moins cette valeur pour être réaffiché
// (32768 = centre, 21824 = course max, donc 400 ~ 2 % de la course).
const int DEBUG_CHANGE_THRESHOLD = 400;

// ------------------------------------------------------------
// MOTEURS
// ------------------------------------------------------------
const int   PWM_FREQ   = 20000;
const int   PWM_RES    = 8;
const float PULSES_REV = 9.0 * 30.0;
const float MAX_RPM    = 150;
const float KP = 0.4, KI = 0.8, FF = 1.2;
const bool  OPEN_LOOP  = true;

struct Wheel {
  const char* name;
  uint8_t pwmPin, dirPin;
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
  // name  PWM  DIR(MCP) invert
  {"FL",   25,  0,       false, 0, 0, 0, 0, true, false, 0},
  {"FR",   26,  1,       true,  0, 0, 0, 0, true, false, 0},
  {"BL",   27,  2,       false, 0, 0, 0, 0, true, false, 0},
  {"_BR",  14,  3,       true,  0, 0, 0, 0, true, false, 0}
};

enum { FL, FR, BL, _BR };

unsigned long lastCtrlMs = 0;
unsigned long lastMs = 0;
unsigned long lastPrintMs = 0;

// ------------------------------------------------------------
// ETAT SRXL2
// ------------------------------------------------------------
uint8_t  rx[80];
uint8_t  rxIdx = 0;
uint16_t chan[16];                 // valeurs brutes des canaux 1..16
bool     rxFailsafe = false;       // le récepteur est en failsafe
unsigned long lastCtrlFrameMs = 0; // dernière trame de canaux valide
unsigned long lastByteMs = 0;      // dernier octet reçu (n'importe lequel)
unsigned long lastHsMs = 0;        // dernière présentation envoyée

// CRC-16 CCITT (poly 0x1021, init 0), envoyé en big-endian
uint16_t crc16(const uint8_t* d, uint8_t n) {
  uint16_t crc = 0;
  for (uint8_t i = 0; i < n; i++) {
    crc ^= (uint16_t)d[i] << 8;
    for (uint8_t b = 0; b < 8; b++)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}

// Envoie un paquet puis jette l'écho reçu sur la broche RX
void sendPacket(uint8_t* p, uint8_t len) {
  Serial2.write(p, len);
  Serial2.flush();
  unsigned long t = micros();
  uint8_t n = 0;
  while (n < len && micros() - t < 4000) {
    if (Serial2.available()) { Serial2.read(); n++; }
  }
}

void sendHandshake(uint8_t dest) {
  uint8_t p[14] = {
    0xA6, 0x21, 14,
    MY_ID, dest,
    10,          // priorité
    0,           // 0 = 115200 bauds seulement
    0,           // info : pas de télémétrie
    (uint8_t)(MY_UID), (uint8_t)(MY_UID >> 8),
    (uint8_t)(MY_UID >> 16), (uint8_t)(MY_UID >> 24),
    0, 0
  };
  uint16_t c = crc16(p, 12);
  p[12] = c >> 8;
  p[13] = c & 0xFF;
  sendPacket(p, 14);
}

void handleHandshake() {
  uint8_t src  = rx[3];
  uint8_t dest = rx[4];
  if (dest == 0x00 || dest == MY_ID) {   // diffusion générale ou pour moi
    sendHandshake(src);
  }
}

// Retourne true si une trame de canaux normale a été lue
bool handleControl() {
  uint8_t len = rx[2];
  uint8_t cmd = rx[3];
  if (cmd > 1 || len < 14) return false;   // 0x02 = VTX, ignoré

  rxFailsafe = (cmd == 1);

  uint32_t mask = (uint32_t)rx[8] | ((uint32_t)rx[9] << 8) |
                  ((uint32_t)rx[10] << 16) | ((uint32_t)rx[11] << 24);
  uint8_t pos = 12;
  for (uint8_t k = 0; k < 32; k++) {
    if (mask & (1UL << k)) {
      if (pos + 2 > len - 2) break;
      uint16_t v = rx[pos] | (rx[pos + 1] << 8);
      pos += 2;
      if (k < 16) chan[k] = v;
    }
  }
  lastCtrlFrameMs = millis();
  return cmd == 0;
}

// Lit le bus. À appeler le plus souvent possible, y compris dans setup().
bool srxlPoll() {
  bool got = false;
  while (Serial2.available()) {
    uint8_t b = Serial2.read();
    lastByteMs = millis();

    if (rxIdx == 0 && b != 0xA6) continue;
    rx[rxIdx++] = b;

    if (rxIdx == 3 && (rx[2] < 5 || rx[2] > sizeof(rx))) { rxIdx = 0; continue; }

    if (rxIdx >= 3 && rxIdx == rx[2]) {
      uint8_t len = rx[2];
      rxIdx = 0;
      uint16_t c = crc16(rx, len - 2);
      if (c != (uint16_t)((rx[len - 2] << 8) | rx[len - 1])) continue;

      if (rx[1] == 0x21) {
        handleHandshake();
      } else if (rx[1] == 0xCD) {
        if (handleControl()) got = true;
      }

      // Les paquets autres que les canaux sont rares : on les affiche
      if (DEBUG_PACKETS && rx[1] != 0xCD) {
        Serial.printf("PKT type 0x%02X len %u :", rx[1], len);
        for (uint8_t i = 0; i < len; i++) Serial.printf(" %02X", rx[i]);
        Serial.println();
      }
    }
  }
  return got;
}

// Si le bus est silencieux, on se présente (toutes les 500 ms)
void srxlIntroduceIfSilent() {
  unsigned long now = millis();
  if (now - lastByteMs > BUS_SILENCE_MS && now - lastHsMs > HANDSHAKE_RETRY_MS) {
    lastHsMs = now;
    sendHandshake(0x00);
  }
}

// ------------------------------------------------------------
// MOTEURS
// ------------------------------------------------------------
void setDuty(Wheel& w, int duty) {
  duty = constrain(duty, 0, 255);
  ledcWrite(w.pwmPin, 255 - duty);   // PWM inversé : BAS = moteur allumé
}

void writeDir(Wheel& w, bool fwd) {
  bool level = fwd ? w.invert : !w.invert;
  mcp.digitalWrite(w.dirPin, level ? HIGH : LOW);
}

void drive(float vx, float vy, float wz) {
  float s[4];
  s[FL]  = vx + vy + wz;
  s[FR]  = vx - vy - wz;
  s[BL]  = vx - vy + wz;
  s[_BR] = vx + vy - wz;

  float m = 1;
  for (int i = 0; i < 4; i++) if (fabs(s[i]) > m) m = fabs(s[i]);
  for (int i = 0; i < 4; i++) wheels[i].target = (s[i] / m) * MAX_RPM;
}

// Valeur SRXL2 (16 bits) -> -1..+1 avec zone morte
float stick(uint16_t v, bool invert) {
  float x = ((int)v - 32768) / STICK_HALF_RANGE;
  x = constrain(x, -1.0, 1.0);
  if (fabs(x) < DEADZONE) return 0;
  float sign = (x > 0) ? 1.0 : -1.0;
  x = sign * (fabs(x) - DEADZONE) / (1.0 - DEADZONE);
  return invert ? -x : x;
}

// ------------------------------------------------------------
// SETUP
// ------------------------------------------------------------
void setup() {
  // 1) Moteurs coupés en tout premier
  for (auto& w : wheels) {
    ledcAttach(w.pwmPin, PWM_FREQ, PWM_RES);
    setDuty(w, 0);
  }

  Serial.begin(115200);

  // 2) Bus SRXL2 EN PREMIER : on écoute le récepteur dès maintenant.
  //    Gros tampon de réception pour ne rien perdre pendant les
  //    opérations lentes (recherche du MCP23017).
  for (int i = 0; i < 16; i++) chan[i] = 32768;
  Serial2.setRxBufferSize(1024);
  Serial2.begin(115200, SERIAL_8N1, SRXL_RX_PIN, SRXL_TX_PIN);
  lastByteMs = millis();

  if (esp_reset_reason() == ESP_RST_BROWNOUT)
    Serial.println("ATTENTION : redemarrage cause par une chute de tension (brownout)");

  // 3) MCP23017 : on attend qu'il réponde, SANS bloquer l'écoute du bus
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setTimeOut(50);

  bool mcpOk = false;
  bool warned = false;
  unsigned long lastProbe = 0;
  while (!mcpOk) {
    srxlPoll();
    srxlIntroduceIfSilent();

    unsigned long t = millis();
    if (lastProbe == 0 || t - lastProbe >= 500) {
      lastProbe = t;
      Wire.beginTransmission(0x20);
      mcpOk = (Wire.endTransmission() == 0);
      if (!mcpOk && !warned) {
        warned = true;
        Serial.println("ATTENTION : MCP23017 introuvable (0x20), nouvelle tentative en continu...");
        Serial.println("  -> verifie son alimentation 3.3V, RESET, A0-A2, SDA/SCL et les pull-ups.");
      }
    }
  }
  if (warned) Serial.println("MCP23017 trouve.");

  mcp.begin();
  for (int i = 0; i < 4; i++) mcp.pinMode(i, OUTPUT);
  for (auto& w : wheels) writeDir(w, true);

  Serial.println();
  Serial.println("================================");
  Serial.println(" ROBOT MECANUM DX8e / AR8020T SRXL2");
  Serial.println("================================");
  Serial.println("Toggle C position 2 = ROUES ON");
  Serial.println("En attente du signal...");
}

// ------------------------------------------------------------
// LOOP
// ------------------------------------------------------------
void loop() {

  // --- 0. Lecture du bus (à chaque tour, avant tout return) ---
  srxlPoll();
  srxlIntroduceIfSilent();

  // --- 1. Commande des roues toutes les 20 ms ---
  if (millis() - lastCtrlMs >= 20) {
    lastCtrlMs = millis();

    bool ok = (lastCtrlFrameMs != 0) &&
              (millis() - lastCtrlFrameMs <= FAILSAFE_MS) &&
              !rxFailsafe;

    bool wheelsEnabled = abs((int)chan[CH_SWITCH] - 32768) < SWITCH_TOLERANCE;

    if (ok && wheelsEnabled) {
      float vx = stick(chan[CH_FORWARD], INV_FORWARD);
      float vy = stick(chan[CH_STRAFE],  INV_STRAFE);
      float wz = stick(chan[CH_TURN],    INV_TURN);
      drive(vx, vy, wz);
    } else {
      drive(0, 0, 0);
    }

    // ---- Affichage seulement si quelque chose a changé ----
    if (DEBUG_INPUTS) {
      static int      lastState = -1;                 // -1 = rien affiché encore
      static uint16_t shown[4] = {0, 0, 0, 0};        // dernières valeurs affichées
      static unsigned long lastDbg = 0;

      const uint16_t cur[4] = {
        chan[CH_FORWARD], chan[CH_STRAFE], chan[CH_TURN], chan[CH_SWITCH]
      };

      // 0 = signal perdu, 1 = roues arrêtées, 2 = roues activées
      int state = !ok ? 0 : (wheelsEnabled ? 2 : 1);

      bool changed = (state != lastState);
      for (int i = 0; i < 4; i++) {
        if (abs((int)cur[i] - (int)shown[i]) >= DEBUG_CHANGE_THRESHOLD) changed = true;
      }

      // Limite à 10 affichages/s max pour ne pas inonder le moniteur
      if (changed && millis() - lastDbg >= 100) {
        lastDbg = millis();
        lastState = state;
        for (int i = 0; i < 4; i++) shown[i] = cur[i];

        Serial.printf("G-Y:%u G-X:%u D-X:%u TOGGLE-C:%u | %s\n",
          cur[0], cur[1], cur[2], cur[3],
          state == 0 ? "SIGNAL PERDU" :
          state == 2 ? "ROUES ACTIVEES" : "ROUES ARRETEES");
      }
    }
  }

  // --- 2. Régulation moteurs toutes les 100 ms ---
  unsigned long now = millis();
  if (now - lastMs < 100) return;
  float dt = (now - lastMs) / 1000.0;
  lastMs = now;

  for (auto& w : wheels) {
    noInterrupts();
    uint32_t p = w.pulses;
    w.pulses = 0;
    interrupts();

    w.rpm = (p / dt) * 60.0 / PULSES_REV;

    float mag = fabs(w.target);
    bool wantFwd = (w.target >= 0);

    if (mag < 1) {
      setDuty(w, 0);
      w.integral = 0;
      w.reversing = false;
      continue;
    }

    if (wantFwd != w.fwd) {
      if (!w.reversing) { w.reversing = true; w.revStart = now; }
      setDuty(w, 0);
      w.integral = 0;
      if (w.rpm < 15 || now - w.revStart > 600) {
        w.fwd = wantFwd;
        writeDir(w, w.fwd);
        w.reversing = false;
      }
      continue;
    }

    if (OPEN_LOOP) {
      setDuty(w, (int)(mag * FF));
    } else {
      float err = mag - w.rpm;
      w.integral += err * dt;
      w.integral = constrain(w.integral, -150, 150);
      float out = KP * err + KI * w.integral + mag * FF;
      setDuty(w, (int)out);
    }
  }

  // --- 3. Affichage RPM seulement si une vitesse a changé ---
  if (DEBUG_RPM && now - lastPrintMs >= 500) {
    static int shownRpm[4] = {0, 0, 0, 0};
    int cur[4] = {
      (int)lroundf(wheels[FL].rpm), (int)lroundf(wheels[BL].rpm),
      (int)lroundf(wheels[FR].rpm), (int)lroundf(wheels[_BR].rpm)
    };
    bool changed = false;
    for (int i = 0; i < 4; i++) if (cur[i] != shownRpm[i]) changed = true;

    if (changed) {
      lastPrintMs = now;
      for (int i = 0; i < 4; i++) shownRpm[i] = cur[i];
      Serial.printf("FL %d | BL %d | FR %d | _BR %d RPM\n",
        cur[0], cur[1], cur[2], cur[3]);
    }
  }
}