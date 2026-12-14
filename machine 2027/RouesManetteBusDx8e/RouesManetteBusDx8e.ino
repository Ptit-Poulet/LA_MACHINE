#include <Arduino.h>
 
// ============================================================
// DIAGNOSTIC SRXL2 - AR8020T + ESP32
// Affiche seulement les canaux qui changent
// Commande serie : 'r' = reprendre la reference (sticks au repos)
//
// ============================================================
 
#define SRXL_RX   16
#define SRXL_TX   17
#define MY_ID     0x30      // Flight controller, unite 0
#define MOVE_THRESHOLD_US  150   // seuil de detection ">>> CHn BOUGE"
#define PRINT_THRESHOLD_US 10    // ignore le bruit < 10 us
#define PRINT_INTERVAL_MS  100   // max 10 lignes / seconde
 
HardwareSerial& srxl = Serial2;
 
uint8_t  buf[80];
uint8_t  idx = 0;
uint32_t lastByteUs = 0;
 
uint16_t chUs[32];            // valeurs en microsecondes
uint32_t chMask = 0;
uint16_t baseUs[32];
bool     baseValid = false;
int      baseCount = 0;
 
uint32_t lastFrameMs = 0;
uint32_t lastHsMs = 0;
int8_t   rssi = 0;
uint16_t frameLoss = 0;
bool     handshakeDone = false;
 
uint16_t lastPrinted[32] = {0};
bool     linkOk = false;
bool     firstShow = true;
 
// CRC16 CCITT (poly 0x1021, init 0)
uint16_t crc16(const uint8_t* d, size_t n) {
  uint16_t crc = 0;
  for (size_t i = 0; i < n; i++) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}
 
// Valeur Spektrum 16 bits -> microsecondes (32768 = 1500 us)
uint16_t toUs(uint16_t raw) {
  return 903 + (uint32_t)raw * 1194UL / 65535UL;
}
 
void sendHandshake(uint8_t dest) {
  uint8_t p[14];
  p[0] = 0xA6; p[1] = 0x21; p[2] = 14;
  p[3] = MY_ID;
  p[4] = dest;
  p[5] = 10;     // priorite
  p[6] = 0;      // baud 115200
  p[7] = 0;      // info
  uint32_t uid = ESP.getEfuseMac() & 0xFFFFFFFF;
  memcpy(&p[8], &uid, 4);
  uint16_t c = crc16(p, 12);
  p[12] = c >> 8; p[13] = c & 0xFF;
  srxl.write(p, 14);
  srxl.flush();
}
 
void handlePacket(const uint8_t* p, uint8_t len) {
  uint8_t type = p[1];
 
  // ---- Handshake ----
  if (type == 0x21 && len >= 14) {
    uint8_t src = p[3], dest = p[4];
    if (src == MY_ID) return;                 // notre propre echo
    if (dest == MY_ID || dest == 0x00 || dest == 0xFF) {
      sendHandshake(src);
      if (!handshakeDone) Serial.printf("[HS] handshake avec 0x%02X OK\n", src);
      handshakeDone = true;
    }
    return;
  }
 
  // ---- Control data ----
  if (type == 0xCD && len >= 14 && p[3] == 0x00) {
    rssi      = (int8_t)p[5];
    frameLoss = p[6] | (p[7] << 8);
    chMask    = p[8] | (p[9] << 8) | (p[10] << 16) | ((uint32_t)p[11] << 24);
 
    const uint8_t* d = &p[12];
    for (int i = 0; i < 32; i++) {
      if (chMask & (1UL << i)) {
        uint16_t raw = d[0] | (d[1] << 8);
        chUs[i] = toUs(raw);
        d += 2;
      }
    }
    lastFrameMs = millis();
 
    // Reference auto apres 20 trames
    if (!baseValid && ++baseCount >= 20) {
      memcpy(baseUs, chUs, sizeof(baseUs));
      baseValid = true;
      Serial.println("[REF] reference prise : bouge un stick / toggle");
    }
 
    // Detection de mouvement
    if (baseValid) {
      static bool moving[32] = {0};
      for (int i = 0; i < 32; i++) {
        if (!(chMask & (1UL << i))) continue;
        bool now = abs((int)chUs[i] - (int)baseUs[i]) > MOVE_THRESHOLD_US;
        if (now && !moving[i]) {
          Serial.printf(">>> CH%d (index %d) BOUGE : %u us\n", i + 1, i, chUs[i]);
        }
        moving[i] = now;
      }
    }
  }
}
 
void feed(uint8_t b) {
  uint32_t t = micros();
  if (t - lastByteUs > 1500) idx = 0;        // trou -> nouvelle trame
  lastByteUs = t;
 
  if (idx == 0 && b != 0xA6) return;
  if (idx < sizeof(buf)) buf[idx++] = b;
 
  if (idx >= 3) {
    uint8_t len = buf[2];
    if (len < 5 || len > sizeof(buf)) { idx = 0; return; }
    if (idx >= len) {
      uint16_t calc = crc16(buf, len - 2);
      uint16_t rx   = (buf[len - 2] << 8) | buf[len - 1];
      if (calc == rx) handlePacket(buf, len);
      idx = 0;
    }
  }
}
 void setup() { Serial.begin(115200); Serial2.begin(115200, SERIAL_8N1, 16, -1); }
void loop() {
  static uint32_t n = 0, t = 0;
  while (Serial2.available()) { Serial.printf("%02X ", Serial2.read()); n++; }
  if (millis() - t > 2000) { t = millis(); Serial.printf("\n[%lu octets recus]\n", n); }
}
// void setup() {
//   Serial.begin(115200);
//   srxl.begin(115200, SERIAL_8N1, SRXL_RX, SRXL_TX);
//   Serial.println("\n=== DIAGNOSTIC SRXL2 ===");
//   Serial.println("Attente du recepteur...");
// }
 
// void loop() {
//   while (srxl.available()) feed(srxl.read());
 
//   // Commande 'r' : refaire la reference
//   if (Serial.available() && Serial.read() == 'r') {
//     baseValid = false; baseCount = 0;
//     Serial.println("[REF] nouvelle reference dans 20 trames (laisse tout au repos)");
//   }
 
//   // Si personne ne parle, on annonce notre presence (broadcast)
//   if (!handshakeDone && lastFrameMs == 0 &&
//       millis() > 100 && millis() - lastHsMs > 100) {
//     lastHsMs = millis();
//     sendHandshake(0x00);
//   }
 
//   // ---- Etat du lien : affiche seulement quand il change ----
//   bool nowOk = (lastFrameMs != 0) && (millis() - lastFrameMs < 500);
//   if (nowOk != linkOk) {
//     linkOk = nowOk;
//     Serial.println(linkOk ? "[LIEN] signal SRXL2 OK"
//                           : "[LIEN] PAS DE TRAME SRXL2 (cablage / port DATA / bind)");
//     if (linkOk) firstShow = true;   // reaffiche tout au retour du signal
//   }
 
//   // ---- Canaux : affiche seulement ceux qui ont change ----
//   static uint32_t lastChangePrint = 0;
//   if (linkOk && millis() - lastChangePrint >= PRINT_INTERVAL_MS) {
//     lastChangePrint = millis();
//     String line = "";
//     for (int i = 0; i < 16; i++) {
//       if (!(chMask & (1UL << i))) continue;
//       if (firstShow || abs((int)chUs[i] - (int)lastPrinted[i]) >= PRINT_THRESHOLD_US) {
//         line += "CH" + String(i + 1) + ":" + String(chUs[i]) + "  ";
//         lastPrinted[i] = chUs[i];
//       }
//     }
//     firstShow = false;
//     if (line.length()) Serial.println(line);
//   }
// }
 