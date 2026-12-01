/*
========================================================
       PROJET ANATOLE - ROBOT 4 ROUES MECANUM
========================================================

MATERIEL :
- ESP32 DevKit (ESP32-WROOM-32, 30 broches)
- Telecommande FlySky FS-i6X
- Recepteur FlySky FS-iA10B
- 4 moteurs brushless 37SG-3625BL (12 V)
- 4 roues Mecanum
- Convertisseur buck 12 V -> 5 V

--------------------------------------------------------
1. BRANCHEMENT DES MOTEURS
--------------------------------------------------------

Position | PWM (vitesse) | CW/CCW (sens) | FG (vitesse)
--------------------------------------------------------
FL Avant gauche :
  Rouge -> D5  | Jaune -> D16 | Orange -> D17

FR Avant droite :
  Noir  -> D25 | Blanc -> D26 | Marron -> D34

BL Arriere gauche :
  Mauve -> D27 | Vert  -> D14 | Bleu   -> D35

BR Arriere droite :
  Gris  -> D32 | Blanc -> D33 | Noir   -> VP (GPIO36)

IMPORTANT :
- Les couleurs correspondent aux rallonges installees.
- PWM : commande de vitesse, active a l'etat bas.
- CW/CCW : commande du sens de rotation.
- FG : retour de vitesse (facultatif).
- PWM moteur : frequence de 10 a 30 kHz.

--------------------------------------------------------
2. BRANCHEMENT DU RECEPTEUR FLYSKY
--------------------------------------------------------

CH1 (S) -> D18 : Joystick droit horizontal
CH2 (S) -> D19 : Joystick droit vertical
CH3 (S) -> D22 : Joystick gauche vertical (optionnel)
CH4 (S) -> D21 : Joystick gauche horizontal

B/VCC (+) -> +5 V du convertisseur buck
B/VCC (-) -> - out du buck
CH1 (-) -> GND ESP32

Les signaux vers l'ESP32 doivent rester <= 3,3 V.

--------------------------------------------------------
3. ALIMENTATION
--------------------------------------------------------

MOTEURS :
- Fil rouge d'origine -> +12 V
- Fil noir d'origine  -> GND alimentation 12 V

CONVERTISSEUR BUCK :
- IN+  -> +12 V alimentation
- IN-  -> GND alimentation
- OUT+ -> +5 V recepteur
- OUT- -> GND recepteur

ESP32 :
- Alimentation par USB-C (pendant les tests)

MASSE COMMUNE :
GND ESP32 = GND recepteur = GND moteurs
          = GND alimentation 12 V

--------------------------------------------------------
4. COMMANDES DU ROBOT
--------------------------------------------------------

Joystick droit :
- Haut / Bas     -> Avancer / Reculer
- Gauche / Droite -> Translation laterale

Joystick gauche :
- Gauche / Droite -> Rotation sur place

Cinematique Mecanum : configuration en X
(sous reserve de verification du montage).

--------------------------------------------------------
5. SECURITE ET VERIFICATIONS
--------------------------------------------------------

- Couper les 12 V avant toute modification.
- Ne jamais appliquer 12 V directement a l'ESP32.
- Verifier les tensions et polarites au multimetre.
- Adapter les signaux > 3,3 V vers l'ESP32.
- Configurer le failsafe radio sur une position neutre.
- Tester les roues soulevees du sol.
- Prevoir un arret materiel de l'alimentation moteurs.
- Garantir un etat d'arret des entrees PWM, meme
  pendant le demarrage ou le reset de l'ESP32.

========================================================
*/


#include <Arduino.h>
#include <math.h>

// ========== BROCHES DES MOTEURS ==========
// Ordre : FL, FR, BL, BR

const int pwmPins[4] = {5, 25, 27, 32};
const int dirPins[4] = {16, 26, 14, 33};

// Inversions à ajuster selon le montage physique
bool inverser[4] = {false, true, false, true};

// ========== RECEPTEUR FLYSKY ==========

const int CH1 = 18; // Joystick droit horizontal
const int CH2 = 19; // Joystick droit vertical
const int CH4 = 21; // Joystick gauche horizontal

// ========== PARAMETRES ==========

const int PWM_FREQ = 20000;
const int PWM_RES = 8;

const int PUISSANCE_MAX = 170; // Sur 255
const int ZONE_MORTE = 80;

int sensPrecedent[4] = {0, 0, 0, 0};

// ========== FONCTIONS ==========

void arreterTout() {
  for (int i = 0; i < 4; i++) {
    ledcWrite(pwmPins[i], 255);
    sensPrecedent[i] = 0;
  }
}

// Convertit une impulsion radio en valeur -1 à +1
float lireAxe(unsigned long impulsion) {
  int valeur = (int)impulsion - 1500;

  if (abs(valeur) < ZONE_MORTE) {
    return 0.0f;
  }

  return constrain(valeur / 500.0f, -1.0f, 1.0f);
}

// Commande un moteur entre -1 et +1
void commanderMoteur(int i, float vitesse) {

  if (inverser[i]) {
    vitesse = -vitesse;
  }

  // Moteur à l'arrêt
  if (fabsf(vitesse) < 0.02f) {
    ledcWrite(pwmPins[i], 255);
    sensPrecedent[i] = 0;
    return;
  }

  int sens = vitesse > 0 ? 1 : -1;

  // Arrêt avant inversion du sens
  if (sens != sensPrecedent[i]) {
    ledcWrite(pwmPins[i], 255);
    delay(150);
    sensPrecedent[i] = sens;
  }

  // Signal de direction
  digitalWrite(dirPins[i],
               sens > 0 ? HIGH : LOW);

  // Intensité de rotation
  int puissance = (int)(
      fabsf(vitesse) * PUISSANCE_MAX
  );

  puissance = constrain(
      puissance, 0, PUISSANCE_MAX
  );

  // PWM actif à l'état BAS
  ledcWrite(pwmPins[i], 255 - puissance);
}

// ========== INITIALISATION ==========

void setup() {

  Serial.begin(115200);

  // Initialisation des moteurs
  for (int i = 0; i < 4; i++) {

    digitalWrite(pwmPins[i], HIGH);
    pinMode(pwmPins[i], OUTPUT);

    digitalWrite(dirPins[i], HIGH);
    pinMode(dirPins[i], OUTPUT);

    ledcAttach(
      pwmPins[i],
      PWM_FREQ,
      PWM_RES
    );

    ledcWrite(pwmPins[i], 255);
  }

  // Récepteur radio
  pinMode(CH1, INPUT);
  pinMode(CH2, INPUT);
  pinMode(CH4, INPUT);

  arreterTout();

  Serial.println("Robot Mecanum pret");
}

// ========== BOUCLE PRINCIPALE ==========

void loop() {

  // Lecture des trois canaux
  unsigned long pulseX =
      pulseIn(CH1, HIGH, 25000);

  unsigned long pulseY =
      pulseIn(CH2, HIGH, 25000);

  unsigned long pulseR =
      pulseIn(CH4, HIGH, 25000);

  // Sécurité : signal absent ou invalide -> si un seul des trois canaux CH1, CH2 ou CH4 ne fonctionne pas, les quatre moteurs sont arrêtés
  /*if (pulseX < 900 || pulseX > 2100 ||
      pulseY < 900 || pulseY > 2100 ||
      pulseR < 900 || pulseR > 2100) {

    arreterTout();
    return;
  }*/

  float x = lireAxe(pulseX);
  float y = lireAxe(pulseY);
  float r = lireAxe(pulseR);

  // ===== CINEMATIQUE MECANUM =====

  float vitesseFL = y + x + r;
  float vitesseFR = y - x - r;
  float vitesseBL = y - x + r;
  float vitesseBR = y + x - r;

  // Normalisation des vitesses
  float maximum = max(
    max(fabsf(vitesseFL), fabsf(vitesseFR)),
    max(fabsf(vitesseBL), fabsf(vitesseBR))
  );

  if (maximum > 1.0f) {
    vitesseFL /= maximum;
    vitesseFR /= maximum;
    vitesseBL /= maximum;
    vitesseBR /= maximum;
  }

  // Commande des quatre moteurs
  commanderMoteur(0, vitesseFL);
  commanderMoteur(1, vitesseFR);
  commanderMoteur(2, vitesseBL);
  commanderMoteur(3, vitesseBR);

  delay(10);
}
