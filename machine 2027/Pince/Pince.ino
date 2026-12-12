// =====================================================================
//  POIGNET DIFFÉRENTIEL (2 servos) + PINCE (1 servo)
//  VERSION SERVOS À ROTATION CONTINUE
// =====================================================================
//
//     write(90)      = ARRÊT
//     write(< 90)    = tourne dans un sens  (plus on s'éloigne de 90, plus ça va vite)
//     write(> 90)    = tourne dans l'autre sens
//
//  COMMENT ÇA MARCHE (différentiel) :
//   - Les 2 servos tournent dans le MÊME sens   -> la pince monte / descend
//   - Les 2 servos tournent en SENS OPPOSÉS     -> la pince tourne gauche / droite
//
//  Comme il n'y a pas de capteur de position, chaque commande fait tourner
//  le moteur pendant un certain TEMPS (voir DUREE_...), puis il s'arrête.
//
//  COMMANDES À ENVOYER PAR LE MONITEUR SÉRIE (1 lettre) :
//     g = rotation vers la Gauche
//     d = rotation vers la Droite
//     h = pince vers le Haut
//     b = pince vers le Bas
//     o = Ouvrir la pince
//     f = Fermer la pince
//     s = STOP immédiat de tous les moteurs
// =====================================================================
 
#include <ESP32Servo.h>
 
// ---------------------------------------------------------------------
// 1) BROCHES (pins) DES SERVOS
// ---------------------------------------------------------------------
const int PIN_DIFF_G = 4;    // Moteur différentiel GAUCHE
const int PIN_DIFF_D = 5;    // Moteur différentiel DROIT
const int PIN_PINCE  = 16;   // Moteur de la PINCE
 
// ---------------------------------------------------------------------
// 2) COMMUNICATION SÉRIE
// ---------------------------------------------------------------------
const long VITESSE_SERIE = 115200;   // Même valeur dans le moniteur série
 
// ---------------------------------------------------------------------
// 3) IMPULSIONS DES SERVOS (en microsecondes)
//    Servo standard : 500 à 2400. Si ça se comporte mal, essaie 1000 à 2000.
// ---------------------------------------------------------------------
const int IMPULSION_MIN = 500;
const int IMPULSION_MAX = 2400;
 
// ---------------------------------------------------------------------
// 4) POINT D'ARRÊT DE CHAQUE MOTEUR (très important !)
//    Normalement 90. Mais si un moteur "avance doucement" à l'arrêt,
//    ajuste sa valeur (ex : 88, 89, 91, 92) jusqu'à ce qu'il soit immobile.
// ---------------------------------------------------------------------
const int ARRET_G     = 90;
const int ARRET_D     = 90;
const int ARRET_PINCE = 90;
 
// ---------------------------------------------------------------------
// 5) VITESSE DES MOTEURS
//    Écart par rapport à l'arrêt : de 0 (très lent / arrêt) à 90 (vitesse max).
//    Exemple : VITESSE_DIFF = 30 -> le moteur reçoit 90+30 = 120 ou 90-30 = 60
// ---------------------------------------------------------------------
const int VITESSE_DIFF  = 30;   // Vitesse des 2 moteurs du différentiel
const int VITESSE_PINCE = 30;   // Vitesse du moteur de la pince
 
// ---------------------------------------------------------------------
// 6) DURÉE DE CHAQUE MOUVEMENT (en millisecondes)
//    1000 ms = 1 seconde. Plus c'est long, plus le mouvement est grand.
// ---------------------------------------------------------------------
const unsigned long DUREE_HAUT_BAS  = 500;   // Montée / descente
const unsigned long DUREE_ROTATION  = 500;   // Rotation gauche / droite
const unsigned long DUREE_PINCE     = 400;   // Ouverture / fermeture
 
// ---------------------------------------------------------------------
// 7) INVERSION DU SENS DE ROTATION
//    Si un moteur tourne à l'envers de ce que tu veux, mets true (ou false).
//    (Sur un différentiel, un moteur est souvent monté en miroir.)
// ---------------------------------------------------------------------
const bool INVERSER_G     = false;
const bool INVERSER_D     = true;
const bool INVERSER_PINCE = false;
 
// =====================================================================
//  VARIABLES INTERNES (normalement, pas besoin de les modifier)
// =====================================================================
Servo servoG;
Servo servoD;
Servo servoPince;
 
// Moments (en ms) où chaque groupe de moteurs doit s'arrêter
unsigned long finDiff  = 0;
unsigned long finPince = 0;
bool diffEnMarche  = false;
bool pinceEnMarche = false;
 
// ---------------------------------------------------------------------
// Fait tourner UN servo. sens = +1 / -1,  vitesse = 0..90
// ---------------------------------------------------------------------
void tournerServo(Servo &servo, int arret, int sens, int vitesse, bool inverser) {
  if (inverser) sens = -sens;
  int valeur = arret + (sens * vitesse);
  servo.write(constrain(valeur, 0, 180));
}
 
// ---------------------------------------------------------------------
// Mouvement du poignet. sensG et sensD valent +1 ou -1.
//   Haut   : G=+1, D=+1   (même sens)
//   Bas    : G=-1, D=-1   (même sens)
//   Gauche : G=-1, D=+1   (sens opposés)
//   Droite : G=+1, D=-1   (sens opposés)
// ---------------------------------------------------------------------
void bougerPoignet(int sensG, int sensD, unsigned long duree) {
  tournerServo(servoG, ARRET_G, sensG, VITESSE_DIFF, INVERSER_G);
  tournerServo(servoD, ARRET_D, sensD, VITESSE_DIFF, INVERSER_D);
  finDiff = millis() + duree;
  diffEnMarche = true;
}
 
// ---------------------------------------------------------------------
// Mouvement de la pince. sens = +1 (ouvrir) ou -1 (fermer)
// ---------------------------------------------------------------------
void bougerPince(int sens, unsigned long duree) {
  tournerServo(servoPince, ARRET_PINCE, sens, VITESSE_PINCE, INVERSER_PINCE);
  finPince = millis() + duree;
  pinceEnMarche = true;
}
 
// ---------------------------------------------------------------------
// Arrêt des moteurs
// ---------------------------------------------------------------------
void arreterPoignet() {
  servoG.write(ARRET_G);
  servoD.write(ARRET_D);
  diffEnMarche = false;
}
 
void arreterPince() {
  servoPince.write(ARRET_PINCE);
  pinceEnMarche = false;
}
 
// ---------------------------------------------------------------------
// SETUP : exécuté une seule fois au démarrage
// ---------------------------------------------------------------------
void setup() {
  Serial.begin(VITESSE_SERIE);
 
  // Réserve les timers PWM de l'ESP32 (nécessaire pour plusieurs servos)
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
 
  // Fréquence standard des servos : 50 Hz
  servoG.setPeriodHertz(50);
  servoD.setPeriodHertz(50);
  servoPince.setPeriodHertz(50);
 
  // Branche chaque servo sur sa broche
  servoG.attach(PIN_DIFF_G, IMPULSION_MIN, IMPULSION_MAX);
  servoD.attach(PIN_DIFF_D, IMPULSION_MIN, IMPULSION_MAX);
  servoPince.attach(PIN_PINCE, IMPULSION_MIN, IMPULSION_MAX);
 
  // Au démarrage : tout est à l'arrêt
  arreterPoignet();
  arreterPince();
 
  Serial.println("=== Pret ! Commandes : g d h b o f s ===");
}
 
// ---------------------------------------------------------------------
// LOOP : exécutée en boucle
// ---------------------------------------------------------------------
void loop() {
 
  // ----- 1) LECTURE DES COMMANDES -----
  if (Serial.available() > 0) {
    char commande = Serial.read();
 
    switch (commande) {
      case 'h':  // Pince vers le haut (2 moteurs, même sens)
        bougerPoignet(+1, +1, DUREE_HAUT_BAS);
        Serial.println("Haut");
        break;
 
      case 'b':  // Pince vers le bas (2 moteurs, même sens inversé)
        bougerPoignet(-1, -1, DUREE_HAUT_BAS);
        Serial.println("Bas");
        break;
 
      case 'g':  // Rotation à gauche (2 moteurs, sens opposés)
        bougerPoignet(-1, +1, DUREE_ROTATION);
        Serial.println("Gauche");
        break;
 
      case 'd':  // Rotation à droite (2 moteurs, sens opposés)
        bougerPoignet(+1, -1, DUREE_ROTATION);
        Serial.println("Droite");
        break;
 
      case 'o':  // Ouvrir la pince
        bougerPince(+1, DUREE_PINCE);
        Serial.println("Ouverture pince");
        break;
 
      case 'f':  // Fermer la pince
        bougerPince(-1, DUREE_PINCE);
        Serial.println("Fermeture pince");
        break;
 
      case 's':  // STOP d'urgence
        arreterPoignet();
        arreterPince();
        Serial.println("STOP");
        break;
 
      case '\n':
      case '\r':
      case ' ':
        break;  // On ignore les retours à la ligne et espaces
 
      default:
        Serial.println("Commande inconnue ! Utilise : g d h b o f s");
        break;
    }
  }
 
  // ----- 2) ARRÊT AUTOMATIQUE QUAND LE TEMPS EST ÉCOULÉ -----
  if (diffEnMarche && millis() >= finDiff) {
    arreterPoignet();
  }
  if (pinceEnMarche && millis() >= finPince) {
    arreterPince();
  }
}
 