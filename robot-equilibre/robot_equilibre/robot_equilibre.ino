/*
  ROBOT AUTO-EQUILIBRE — VERSION v13
  ESP32 DevKit · 2 x BTS7960 · MPU-6050/6500 · 2 encodeurs REV · moteurs REV HD Hex (5:1 + 3:1) · batterie 2S

  EQUILIBRE
  - Commande LQR (calculee sur un modele du robot) a 1000 decisions par seconde + boucle de cap au gyroscope
  - v11 : l'accelerometre n'est ecoute que quand le robot ne secoue pas (fini les "fausses pentes" qui
          faisaient balancer le robot de +-4 deg avec les moteurs a fond, journaux 11 et 12)
  - v11 : vitesse filtree pour la boucle de position (casse le balancement rapide)
  - v11 : reserve de puissance : si les moteurs sont presque a fond, il ralentit et se penche pour freiner
  - v11 : priorite a l'equilibre quand il tourne vite (il ne tombe plus en tournant)
  - v11 : mode Douceur (verre d'eau) : il peut se pencher plus pour freiner s'il part trop vite
  - Zone morte de chaque roue compensee (mesuree a l'etape 3), gyro filtre, amortissement doux a faible puissance
  - Apprentissage automatique du zero, auto-reglage optionnel

  v12 : amortissement 0,9 (3 fois moins de tremblement), reglages remis a neuf (ils etaient au minimum),
        20 figures (Oui, Non, Etoile, Valse, Moonwalk, Timide, Fleur, Spectacle...), securite "bloque",
        le cap ne s'accumule plus quand il est coince, journal avec Kp/Kd/mode/version

  v13 : ANTI-VIBRATION automatique (compensation de zone morte qui se reduit si les moteurs vibrent),
        rampe plus douce, cap plus calme (petite erreur ignoree, gyro filtre), mode Douceur plus vif,
        la page montre ce que le robot recoit du joystick, journal avec joystick et anti-vibration,
        curseurs limites (plus de reglages 5 fois trop faibles), reglages remis a neuf

  SECURITES ET DIAGNOSTICS
  - Coupure au-dela de 65 deg, emballement, MPU perdu, toupie, page qui ne repond plus
  - Sens des moteurs et des encodeurs verifies et corriges tout seuls (v11 : aussi UN seul encodeur a l'envers)
  - Roue ou encodeur en panne : avertissement sur la page ; v11 : les DEUX roues sans force -> coupure (batterie ?)
  - v11 : DIAGNOSTIC automatique (roues en l'air) : chaque roue, chaque encodeur, estimation de la batterie
  - Journal des 10 dernieres secondes a telecharger (CSV) ; version du programme affichee sur la page

  UTILISATION
  - Wi-Fi "Robot-Equilibre" (mot de passe 12345678), puis http://192.168.4.1
  - Mise a jour par Wi-Fi : http://192.168.4.1/update avec le fichier 3-robot-equilibre-OTA-wifi.bin
  - MPU monte dans n'importe quel sens : etapes 1 et 2 de la page ; sens des roues : etape 3
  - Modes : Normal, Douceur (verre d'eau), Sport ; 12 figures ; mode Roues (sur support)

  AUCUNE bibliotheque a installer : tout vient avec la carte ESP32 dans l'IDE Arduino.
  ALIMENTATION : jamais 7,4 V sur une broche de l'ESP32 ; MPU et encodeurs en 3V3 ; GND commun.
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Update.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// ======================= BROCHES =======================
const int G_RPWM = 27, G_LPWM = 13;   // driver moteur GAUCHE
const int D_RPWM = 15, D_LPWM = 17;   // driver moteur DROIT
const int PIN_SDA = 21, PIN_SCL = 22; // MPU-6050
const int ENC_G_A = 32, ENC_G_B = 33; // encodeur gauche
const int ENC_D_A = 25, ENC_D_B = 26; // encodeur droit
const int PIN_BUZZ = 2;

// ======================= SENS (modifiables depuis la page, sauvegardes) =======================
volatile int SENS_ANGLE = 1;   // l'angle doit etre POSITIF quand le robot penche en AVANT
volatile int SENS_MOT_G = 1;   // PWM positif = roue gauche vers l'AVANT
volatile int SENS_MOT_D = -1;  // PWM positif = roue droite vers l'AVANT (inverse sur le robot d'Aboubacar)
volatile int ECH_MOT = 0;      // 1 = les sorties moteur GAUCHE/DROITE sont echangees (driver gauche branche sur le moteur droit)
volatile int ECH_ENC = 0;      // 1 = les encodeurs GAUCHE/DROIT sont echanges
volatile int SENS_ENC_G = 1;   // le compteur gauche doit MONTER quand la roue va en AVANT
volatile int SENS_ENC_D = 1;   // le compteur droit doit MONTER quand la roue va en AVANT
volatile int SENS_LACET = 1;   // tourner a GAUCHE doit donner une vitesse de rotation POSITIVE

// ======================= ROBOT =======================
const float IMP_TOUR   = 423.0;          // impulsions par tour de roue (5:1 + 3:1)
const float ROUE_M     = 0.090;          // diametre roue (m)
const float M_PAR_IMP  = 3.14159265f * ROUE_M / IMP_TOUR;
const float VOIE_M     = 0.30;           // distance entre les 2 roues (m) environ
const float DT         = 0.001f;         // boucle a 1000 Hz (1000 decisions par seconde)
const int   PERIODE_MS = 1;
const float ALPHA      = 1.0f - DT / 0.4f; // filtre complementaire (gyro + accelerometre)
const int   PWM_FREQ   = 20000, PWM_BITS = 8;
const float ANGLE_COUPURE = 65.0f;       // degres : les roues travaillent jusqu'a 65 deg (au-dela il est couche)
const float ANGLE_ARMEMENT = 6.0f;       // degres : le robot s'arme tout seul s'il est tenu a moins de 6 deg du zero pendant 1 s

const char* WIFI_NOM = "Robot-Equilibre";
const char* WIFI_MDP = "12345678";

// ======================= REGLAGES (modifiables depuis la page, sauvegardes) =======================
// Valeurs de depart : LQR calcule sur le modele du robot, puis ajuste pour resister au jeu des reducteurs.
// Verifiees en simulation sur 40 robots tires au hasard (masse +-30 %, centre de gravite 3,5 a 10 cm,
// jeu 0,3 a 3 deg, batterie 6,8 a 8,3 V, MPU monte dans n'importe quel sens) : 0 chute sur 120 essais.
#define KP_DEF 58.7f    // v9 : re-optimise avec le VRAI frottement des moteurs (mesure dans les journaux)
#define KD_DEF 0.90f   // v12 : moins d'amortissement = 3 fois moins de tremblement (simulation 60 robots, aussi sur)
#define KV_DEF 15.0f
#define KX_DEF 4.8f
#define MORT_DEF 0.0f
#define MORTG_DEF 45.0f   // mesure sur le robot d'Aboubacar (journaux) : roue gauche ~70 PWM, droite ~100 PWM
#define MORTD_DEF 65.0f
#define FG_DEF 24.0f
#define TV_DEF 0.0f      // astuce "vitesse par le gyroscope" : disponible (Expert) mais coupee par defaut
#define KS_DEF 0.8f     // astuce "amortissement plus doux quand les moteurs poussent a peine"
#define KIX_DEF 0.0f
#define TA_DEF 1.5f     // v11 : l'accelerometre corrige lentement (1,5 s) et SEULEMENT quand le robot ne secoue pas
#define QA_DEF 1000.0f  // v11 : au-dela de 1000 deg/s2, l'accelerometre est ignore
#define FV_DEF 3.0f
#define DIAG_VNOM_DEF 0.45f   // calcule avec le frottement mesure sur le robot d'Aboubacar (estimation)     // v11 : vitesse filtree a 3 Hz pour la boucle de position (casse le balancement rapide)
// modele du robot pour deviner la vitesse rapide avec le gyroscope (le jeu des reducteurs trompe les encodeurs)
// moment cinetique autour du point de contact : D*a + G2*theta'' = G1*sin(theta)
const float IMU_A = 5.08f;    // G1/D (m/s2 par rad)
const float IMU_B = 0.0975f;  // G2/D (m par rad)
struct Reglages {
  // valeurs LQR calculees pour TON robot (modele estime : 1,5 kg, centre de gravite ~6 cm au-dessus de l'axe)
  float kp = KP_DEF;   // PWM par degre
  float kd = KD_DEF;   // PWM par degre/s
  float ki = 0.0f;     // PWM par degre*s
  float kv = KV_DEF;   // degres d'inclinaison par m/s d'erreur de vitesse
  float kx = KX_DEF;   // degres d'inclinaison par m d'erreur de position
  float kc = 3.0f;     // PWM par degre d'erreur de cap (rotation)
  float kcd = 0.6f;    // PWM par degre/s d'erreur de vitesse de rotation
  float zero = 0.0f;   // angle d'equilibre (calibre)
  float mort = MORT_DEF;  // zone morte moteur (PWM ajoute pour vaincre le frottement du reducteur)
  float mortG = MORTG_DEF, mortD = MORTD_DEF;   // zone morte MESUREE de chaque roue (etape 3) : PWM ou la roue commence a tourner
  float fg = FG_DEF;      // filtre anti-vibration sur le gyroscope (Hz)
  float tv = TV_DEF;      // vitesse : temps de fusion encodeurs/gyroscope (s) (0 = encodeurs seuls)
  float ks = KS_DEF;      // amortissement quand les moteurs poussent a peine (1 = normal, 0.5 = moitie)
  float kix = KIX_DEF;    // memoire de la position (deg par m.s)
  float ta = TA_DEF;      // temps de confiance de l'accelerometre (s)
  float qa = QA_DEF;      // au-dela de cette acceleration angulaire (deg/s2), l'accelerometre est ignore
  float fv = FV_DEF;
  float rampe = 25.0f;    // v13 : largeur de la rampe de compensation de zone morte (PWM)
  float bandeCap = 2.5f;  // v13 : erreur de cap ignoree (deg) quand on ne demande pas de tourner      // filtre de la vitesse pour la boucle de position (Hz) (0 = pas de filtre)
} R;

// ======================= MODES =======================
// l'auto-reglage et les boutons restent dans une zone SURE autour des valeurs calculees
// (testee en simulation sur des robots tires au hasard : plus lourds, plus hauts, plus de jeu...)
void borner() {
  Reglages d;
  R.kp = constrain(R.kp, d.kp * 0.6f, d.kp * 1.6f); R.kd = constrain(R.kd, d.kd * 0.5f, d.kd * 1.6f);
  R.kv = constrain(R.kv, d.kv * 0.4f, d.kv * 2.0f); R.kx = constrain(R.kx, d.kx * 0.3f, d.kx * 2.5f);
}
struct Mode { const char* nom; float vmax, tau, rmax, inclMax, pwmMax; };
// vmax m/s, tau = douceur des accelerations (s), rmax deg/s, inclinaison max (deg), PWM max
Mode MODES[3] = {
  {"Normal",  0.45f, 0.35f, 150.0f, 7.0f, 255.0f},
  {"Douceur", 0.22f, 0.90f,  35.0f, 2.5f, 255.0f},   // verre d'eau
  {"Sport",   0.60f, 0.35f, 200.0f, 7.5f, 255.0f},
};
volatile int modeActif = 0;

// ======================= ETAT PARTAGE =======================
Preferences prefs;
WebServer serveur(80);
portMUX_TYPE muxEnc = portMUX_INITIALIZER_UNLOCKED;
volatile long encG = 0, encD = 0;
volatile uint8_t etG = 0, etD = 0;
const int8_t QT[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

enum Etat { DESARME, ARMEMENT, ARME, TOMBE };
volatile Etat etat = DESARME;
volatile float angle = 0, gyroP = 0, gyroL = 0, vitesse = 0, position = 0, cap = 0;
volatile float pwmG = 0, pwmD = 0;
volatile float joyV = 0, joyR = 0;       // consignes joystick (-1..1)
volatile uint32_t dernierJoy = 0;
volatile bool demandeStop = false, demandeZero = false;
volatile bool verrou = true;             // au demarrage / apres STOP : coucher puis relever le robot (ou ARMER) pour l'autoriser
volatile bool demandeArmer = false;
volatile float armRestant = 0;           // progression de l'armement (0..1 s)
volatile bool autoReglage = false;       // le robot ajuste lui-meme Kp, Kd, Kv, Kx
char reglMsg[90] = "";
volatile bool otaEnCours = false;        // mise a jour Wi-Fi en cours : moteurs coupes
volatile int conduite = 0;               // 0 = EQUILIBRE, 1 = ROUES (sur support)
volatile int raisonCoupure = 0;          // 0 rien, 1 chute > 65 deg, 2 emballement, 3 MPU perdu, 4 STOP, 5 toupie, 6 encodeur inverse (corrige), 7 sens des moteurs inverse (corrige), 8 aucune roue ne tourne (batterie ?)
volatile bool encGmort = false, encDmort = false;   // encodeur qui ne compte rien alors que son moteur tourne fort
// ---------- JOURNAL du dernier essai (100 mesures par seconde, 10 s) : a telecharger depuis la page ----------
struct Ligne { uint32_t t; int16_t a, g, c, u, v, x, pg, pd; int16_t cg, cd; int16_t vr, rr; uint8_t km; uint8_t e; };
volatile float jVR = 0, jRR = 0, jKM = 1;   // v13 : consigne du joystick (vitesse, rotation) et anti-vibration, pour le journal
const int NJ = 1000;
Ligne journal[NJ]; volatile int jN = 0, jDebut = 0;
float jAC = 0, jU = 0, jVG = 0, jVD = 0;   // derniere consigne d'angle et commande (pour le journal)
void journaliser(float angleCibleJ, float uJ);
volatile int autoPhase = -1;             // auto-calibrage des sens (-1 = inactif)
volatile int diagPhase = -1;             // diagnostic des roues (-1 = inactif, 0 = roue gauche, 1 = roue droite)
char diagMsg[260] = "";
volatile float reserveAff = 0;           // pour la page : moteurs presque a fond (0..1)
const char* VERSION = "v13";
const float DIAG_PWM = 160.0f;           // puissance du diagnostic (63 %)
const float DIAG_VNOM = DIAG_VNOM_DEF;   // vitesse attendue d'une roue en l'air a 160 PWM, batterie chargee (m/s)
char autoMsg[200] = "";
volatile bool aSauver = false;           // demande d'enregistrement (fait dans loop)
volatile int figureDemandee = -1;
volatile int figureActive = -1;
volatile int bipsADonner = 0;
volatile int testCote = -1, testPwm = 0;      // test moteurs depuis la page (robot desarme)
volatile uint32_t dernierTest = 0;
volatile long cptG = 0, cptD = 0;             // compteurs encodeurs (pour la page)
float biaisGx = 0, biaisGy = 0, biaisGz = 0;
// ORIENTATION DU MPU (reglee par la procedure "capteur" de la page) : vecteurs unitaires dans le repere du MPU
float UP[3] = {0, 0, 1};    // le "haut" du robot
float AV[3] = {1, 0, 0};    // l'"avant" du robot
float AXE[3] = {0, 1, 0};   // axe des roues (= UP x AV) : rotation de tangage
volatile bool capteurOK = false;
float zeroCalib = 0;   // zero mesure par la procedure capteur (l'apprentissage reste a +-20 deg de lui)   // la procedure capteur a ete faite (sinon : pas d'armement)
volatile int calPhase = 0;  // 0 rien, 1 mesure "droit", 3 mesure "penche en avant"
char calMsg[120] = "";
volatile uint32_t lpMax = 0;   // plus long tour de boucle (us) sur la derniere seconde
float dot3(const float* a, const float* b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
bool mpuOK = false;
uint8_t MPU_ADR = 0x68;
volatile int erreursMPU = 0;

// ======================= ENCODEURS =======================
void IRAM_ATTR isrG() {
  uint8_t s = (digitalRead(ENC_G_A) << 1) | digitalRead(ENC_G_B);
  portENTER_CRITICAL_ISR(&muxEnc); encG += QT[(etG << 2) | s]; etG = s; portEXIT_CRITICAL_ISR(&muxEnc);
}
void IRAM_ATTR isrD() {
  uint8_t s = (digitalRead(ENC_D_A) << 1) | digitalRead(ENC_D_B);
  portENTER_CRITICAL_ISR(&muxEnc); encD += QT[(etD << 2) | s]; etD = s; portEXIT_CRITICAL_ISR(&muxEnc);
}

// ======================= MOTEURS =======================
const int PINS_PWM[4] = {G_RPWM, G_LPWM, D_RPWM, D_LPWM};
void pwmInit() {
  for (int i = 0; i < 4; i++) {
    pinMode(PINS_PWM[i], OUTPUT); digitalWrite(PINS_PWM[i], LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PINS_PWM[i], PWM_FREQ, PWM_BITS);
#else
    ledcSetup(i, PWM_FREQ, PWM_BITS); ledcAttachPin(PINS_PWM[i], i);
#endif
  }
}
void pwmEcrire(int idx, int val) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PINS_PWM[idx], val);
#else
  ledcWrite(idx, val);
#endif
}
void moteur(int cote, float v) {          // cote 0 = gauche, 1 = droit ; v = -255..255
  v *= (cote == 0 ? SENS_MOT_G : SENS_MOT_D);
  int a = (int)constrain(fabsf(v), 0.0f, 255.0f);
  int r = (cote ^ ECH_MOT) * 2;          // sortie physique (peut etre echangee)
  if (v >= 0) { pwmEcrire(r + 1, 0); pwmEcrire(r, a); }
  else        { pwmEcrire(r, 0);     pwmEcrire(r + 1, a); }
}
void moteursStop() { moteur(0, 0); moteur(1, 0); pwmG = pwmD = 0; }

// ======================= MPU-6050 =======================
void mpuEcrire(uint8_t reg, uint8_t val) { Wire.beginTransmission(MPU_ADR); Wire.write(reg); Wire.write(val); Wire.endTransmission(); }
void scanI2C() {
  Serial.print("Scan I2C : ");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { Serial.printf("0x%02X ", a); n++; } }
  Serial.println(n ? "" : "AUCUN appareil trouve -> verifie SDA=21, SCL=22, VCC=3V3, GND");
}
bool mpuInit() {
  const uint8_t adr[2] = {0x68, 0x69};
  int i = 0;
  for (; i < 2; i++) { Wire.beginTransmission(adr[i]); if (Wire.endTransmission() == 0) break; }
  if (i == 2) return false;
  MPU_ADR = adr[i];
  Serial.printf("MPU trouve a l'adresse 0x%02X\n", MPU_ADR);
  mpuEcrire(0x6B, 0x01); mpuEcrire(0x1A, 0x03); mpuEcrire(0x1B, 0x08); mpuEcrire(0x1C, 0x08);
  return true;
}
bool mpuLire(float* a, float* g) {
  Wire.beginTransmission(MPU_ADR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADR, 14) != 14) return false;
  int16_t r[7]; for (int i = 0; i < 7; i++) { int h = Wire.read(); int l = Wire.read(); r[i] = (int16_t)((h << 8) | l); }
  for (int i = 0; i < 3; i++) a[i] = r[i] / 8192.0f;
  for (int i = 0; i < 3; i++) g[i] = r[i + 4] / 65.5f;
  return true;
}
void calibrerGyro() {   // robot immobile pendant ~1 s
  float s[3] = {0, 0, 0}, a[3], g[3]; int n = 0;
  for (int i = 0; i < 400; i++) { if (mpuLire(a, g)) { for (int k = 0; k < 3; k++) s[k] += g[k]; n++; } delay(2); }
  if (n) { biaisGx = s[0] / n; biaisGy = s[1] / n; biaisGz = s[2] / n; }
}

// ======================= FIGURES =======================
// une etape : 'A' avancer (metres, signe = sens), 'T' tourner sur place (degres, + = gauche),
//             'C' arc de cercle de 35 cm de rayon (degres, + = gauche), 'P' pause (s)
struct Etape { char type; float valeur; };
const Etape FIG_360[]      = {{'T', 360}, {'P', 0.5f}};
const Etape FIG_ALLERRET[] = {{'A', 1.0f}, {'P', 0.5f}, {'T', 180}, {'P', 0.3f}, {'A', 1.0f}, {'P', 0.5f}, {'T', 180}};
const Etape FIG_CARRE[]    = {{'A', 0.5f}, {'T', 90}, {'A', 0.5f}, {'T', 90}, {'A', 0.5f}, {'T', 90}, {'A', 0.5f}, {'T', 90}};
const Etape FIG_DANSE[]    = {{'T', 45}, {'T', -90}, {'T', 45}, {'A', 0.15f}, {'A', -0.15f}, {'T', 360}, {'A', 0.15f}, {'A', -0.15f}};
const Etape FIG_SLALOM[]   = {{'T', 30}, {'A', 0.4f}, {'T', -60}, {'A', 0.4f}, {'T', 60}, {'A', 0.4f}, {'T', -30}};
const Etape FIG_CERCLE[]   = {{'C', 360}};
const Etape FIG_HUIT[]     = {{'C', 360}, {'C', -360}};
const Etape FIG_TOUPIE[]   = {{'T', 720}, {'P', 0.5f}, {'T', -720}};
const Etape FIG_SALUT[]    = {{'A', 0.08f}, {'A', -0.08f}, {'P', 0.3f}, {'A', 0.08f}, {'A', -0.08f}};
const Etape FIG_ZIGZAG[]   = {{'T', 45}, {'A', 0.3f}, {'T', -90}, {'A', 0.3f}, {'T', 90}, {'A', 0.3f}, {'T', -45}};
const Etape FIG_PATROUILLE[] = {{'A', 0.5f}, {'P', 0.5f}, {'A', -0.5f}, {'P', 0.5f}, {'A', 0.5f}, {'P', 0.5f}, {'A', -0.5f}};
const Etape FIG_DEMO[]     = {{'T', 90}, {'A', 0.3f}, {'C', 180}, {'A', 0.3f}, {'T', -90}, {'T', 360}, {'A', 0.1f}, {'A', -0.1f}, {'C', -360}};
// v12 : nouvelles figures pour les demonstrations
const Etape FIG_OUI[]      = {{'A', 0.05f}, {'A', -0.05f}, {'A', 0.05f}, {'A', -0.05f}, {'A', 0.05f}, {'A', -0.05f}};
const Etape FIG_NON[]      = {{'T', 25}, {'T', -50}, {'T', 50}, {'T', -50}, {'T', 25}};
const Etape FIG_ETOILE[]   = {{'A', 0.4f}, {'T', 144}, {'A', 0.4f}, {'T', 144}, {'A', 0.4f}, {'T', 144}, {'A', 0.4f}, {'T', 144}, {'A', 0.4f}, {'T', 144}};
const Etape FIG_VALSE[]    = {{'C', 180}, {'R', 360}, {'C', -180}, {'R', -360}, {'C', 180}, {'R', 360}};
const Etape FIG_MOON[]     = {{'A', -0.12f}, {'T', 12}, {'T', -24}, {'T', 12}, {'A', -0.12f}, {'T', 12}, {'T', -24}, {'T', 12}, {'A', -0.12f}, {'R', 360}};
const Etape FIG_TIMIDE[]   = {{'A', 0.25f}, {'P', 0.4f}, {'A', -0.35f}, {'T', 180}, {'P', 1.2f}, {'T', -180}, {'A', 0.08f}, {'A', -0.08f}};
const Etape FIG_FLEUR[]    = {{'C', 180}, {'T', 90}, {'C', 180}, {'T', 90}, {'C', 180}, {'T', 90}, {'C', 180}, {'T', 90}};
const Etape FIG_SHOW[]     = {{'A', 0.08f}, {'A', -0.08f}, {'P', 0.5f}, {'R', 360}, {'P', 0.3f}, {'A', 0.05f}, {'A', -0.05f}, {'A', 0.05f}, {'A', -0.05f},
                              {'C', 180}, {'R', 360}, {'C', -180}, {'A', -0.12f}, {'T', 12}, {'T', -24}, {'T', 12}, {'A', -0.12f},
                              {'T', 25}, {'T', -50}, {'T', 25}, {'P', 0.3f}, {'R', 720}, {'P', 0.5f}, {'R', -720}, {'P', 0.5f}, {'A', 0.08f}, {'A', -0.08f}};
#define NB(x) (int)(sizeof(x) / sizeof(x[0]))
struct Figure { const char* nom; const Etape* e; int n; };
const Figure FIGURES[] = {
  {"Tour 360", FIG_360, NB(FIG_360)}, {"Aller-retour", FIG_ALLERRET, NB(FIG_ALLERRET)}, {"Carre", FIG_CARRE, NB(FIG_CARRE)},
  {"Danse", FIG_DANSE, NB(FIG_DANSE)}, {"Slalom", FIG_SLALOM, NB(FIG_SLALOM)}, {"Cercle", FIG_CERCLE, NB(FIG_CERCLE)},
  {"Huit", FIG_HUIT, NB(FIG_HUIT)}, {"Toupie", FIG_TOUPIE, NB(FIG_TOUPIE)}, {"Salut", FIG_SALUT, NB(FIG_SALUT)},
  {"Zigzag", FIG_ZIGZAG, NB(FIG_ZIGZAG)}, {"Patrouille", FIG_PATROUILLE, NB(FIG_PATROUILLE)}, {"Demo", FIG_DEMO, NB(FIG_DEMO)},
  {"Oui", FIG_OUI, NB(FIG_OUI)}, {"Non", FIG_NON, NB(FIG_NON)}, {"Etoile", FIG_ETOILE, NB(FIG_ETOILE)}, {"Valse", FIG_VALSE, NB(FIG_VALSE)},
  {"Moonwalk", FIG_MOON, NB(FIG_MOON)}, {"Timide", FIG_TIMIDE, NB(FIG_TIMIDE)}, {"Fleur", FIG_FLEUR, NB(FIG_FLEUR)}, {"Spectacle", FIG_SHOW, NB(FIG_SHOW)},
};
const int NB_FIG = NB(FIGURES);

// ======================= BOUCLE DE CONTROLE (tache a 200 Hz) =======================
// conduite 0 = EQUILIBRE (robot au sol) ; conduite 1 = ROUES (robot sur support : le joystick pilote les roues directement)
const float FF_PWM = 220.0f;   // PWM par m/s (pleine puissance en 2S ~ 1,15 m/s)
const float KP_ROUE = 120.0f;  // correction de vitesse de roue en mode ROUES

void tacheControle(void*) {
  TickType_t prochain = xTaskGetTickCount();
  float a[3], g[3];
  const int NV = 40; long histG[NV] = {0}, histD[NV] = {0}; int iv = 0;   // vitesse mesuree sur 40 ms
  float vG = 0, vD = 0;
  float integ = 0, xCible = 0, capCible = 0;
  float v1 = 0, vRef = 0, r1 = 0, rRef = 0;   // filtres de douceur
  float reserve = 0;
  float kMort = 1.0f;                         // v13 : facteur anti-vibration de la compensation de zone morte (0,3..1)                          // 0 = assez de puissance, 1 = moteurs presque a fond
  float tStable = 0, satT = 0, tDepuisArme = 0;
  int fIdx = -1, fEtape = 0; float fDepart = 0, fTemps = 0; bool fInit = false;   // figure en cours

  float cAcc[3] = {0, 0, 0}, cGyr[3] = {0, 0, 0}, cDev = 0; int cN = 0;   // mesures de la procedure capteur
  uint32_t tPrec = micros(), tSec = millis(), lpLocal = 0;
  for (;;) {
    vTaskDelayUntil(&prochain, pdMS_TO_TICKS(PERIODE_MS));
    { uint32_t mu = micros(); uint32_t d = mu - tPrec; tPrec = mu; if (d > lpLocal) lpLocal = d; if (millis() - tSec >= 1000) { tSec = millis(); lpMax = lpLocal; lpLocal = 0; } }
    { static int jk = 0; static uint32_t tFin = 0; static bool etaitA = false;   // journal : pendant l'essai + 1 s apres
      if (etaitA && etat != ARME) tFin = millis();
      if (!etaitA && etat == ARME) { jN = 0; jDebut = 0; jk = 1000; }   // nouvel essai : le journal repart de zero
      etaitA = (etat == ARME);
      if (++jk >= (int)(0.01f / DT)) { jk = 0; if (etat == ARME || millis() - tFin < 1000) journaliser(jAC, jU); } }
    if (otaEnCours) { moteursStop(); etat = DESARME; continue; }
    const Mode& M = MODES[modeActif];

    // ---------- capteurs ----------
    bool lu = mpuOK && mpuLire(a, g);
    erreursMPU = lu ? 0 : min(erreursMPU + 1, 1000);
    if (lu) {
      float gc[3] = {g[0] - biaisGx, g[1] - biaisGy, g[2] - biaisGz};
      float accAngle = atan2f(-dot3(a, AV), dot3(a, UP)) * 57.29578f * SENS_ANGLE;
      float gp = dot3(gc, AXE) * SENS_ANGLE;
      gyroP = gp;
      gyroL = dot3(gc, UP) * SENS_LACET;
      // FUSION v11 : l'accelerometre ne corrige l'angle que quand il dit la verite.
      // Quand le robot secoue (acceleration du corps, MPU haut place, MPU sur mousse), l'accelerometre
      // voit des "fausses pentes" de plusieurs g -> on l'ignore et on fait confiance au gyroscope.
      { static float gpP = 0, thdd = 0;
        thdd += ((gp - gpP) / DT - thdd) * 0.1f; gpP = gp;            // acceleration angulaire (deg/s2), filtree
        float an = sqrtf(dot3(a, a));
        float w = constrain(1.0f - fabsf(an - 1.0f) / 0.2f, 0.0f, 1.0f) * constrain(1.0f - fabsf(thdd) / R.qa, 0.0f, 1.0f);
        if (millis() < 4000) w = 1.0f;                                  // au demarrage : on prend vite l'angle reel
        float kA = constrain(DT / R.ta * w, 0.0f, 1.0f);
        float aG = angle + gp * DT;
        angle = aG + kA * (accAngle - aG); }
      // ---------- procedure "capteur" : robot tenu droit (1) puis penche en avant (3) ----------
      if (calPhase == 1 || calPhase == 3) {
        if (etat == ARME || conduite == 1) { calPhase = 0; strcpy(calMsg, "Impossible pendant l'equilibre."); }
        else {
          static float g0[3];
          if (cN == 0) for (int k = 0; k < 3; k++) g0[k] = g[k];
          for (int k = 0; k < 3; k++) { cAcc[k] += a[k]; cGyr[k] += g[k]; }
          cDev = max(cDev, fabsf(g[0] - g0[0]) + fabsf(g[1] - g0[1]) + fabsf(g[2] - g0[2]));   // le robot bouge-t-il ?
          cN++;
          if (cN >= (calPhase == 1 ? (int)(0.8f / DT) : (int)(0.4f / DT))) {
            float m[3] = {cAcc[0] / cN, cAcc[1] / cN, cAcc[2] / cN};
            float n = sqrtf(dot3(m, m));
            if (n < 0.8f || n > 1.2f) { strcpy(calMsg, "ECHEC : le MPU donne des valeurs bizarres (fils ? 3V3 ?). Recommence."); }
            else if (calPhase == 1) {
              float gm[3] = {cGyr[0] / cN, cGyr[1] / cN, cGyr[2] / cN};
              if (cDev > 40) strcpy(calMsg, "ECHEC : le robot a bouge pendant la mesure. Tiens-le immobile et recommence l'etape 1.");
              else {
                biaisGx = gm[0]; biaisGy = gm[1]; biaisGz = gm[2];
                for (int k = 0; k < 3; k++) UP[k] = m[k] / n;
                strcpy(calMsg, "Etape 1 OK. Maintenant PENCHE-LE EN AVANT (environ 30 degres), tiens-le immobile, puis appuie sur Etape 2.");
                calPhase = 2; cN = 0; for (int k = 0; k < 3; k++) { cAcc[k] = 0; cGyr[k] = 0; } cDev = 0;
                continue;
              }
            } else {
              float d = dot3(m, UP);
              float p[3] = {m[0] - d * UP[0], m[1] - d * UP[1], m[2] - d * UP[2]};
              float np = sqrtf(dot3(p, p));
              float incl = atan2f(np, d) * 57.29578f;
              if (incl < 12 || incl > 75) { snprintf(calMsg, sizeof(calMsg), "ECHEC : penche de %.0f degres seulement. Penche-le plus (environ 30 degres) et recommence l'etape 2.", incl); calPhase = 2; cN = 0; for (int k = 0; k < 3; k++) { cAcc[k] = 0; cGyr[k] = 0; } cDev = 0; continue; }
              for (int k = 0; k < 3; k++) AV[k] = -p[k] / np;
              AXE[0] = UP[1] * AV[2] - UP[2] * AV[1]; AXE[1] = UP[2] * AV[0] - UP[0] * AV[2]; AXE[2] = UP[0] * AV[1] - UP[1] * AV[0];
              SENS_ANGLE = 1; R.zero = 0; zeroCalib = 0; angle = atan2f(-dot3(a, AV), dot3(a, UP)) * 57.29578f;
              verrou = true; aSauver = true; capteurOK = true;
              snprintf(calMsg, sizeof(calMsg), "CAPTEUR REGLE et enregistre (penche de %.0f deg). Le zero = la position de l'etape 1.", incl);
            }
            calPhase = 0; cN = 0; for (int k = 0; k < 3; k++) { cAcc[k] = 0; cGyr[k] = 0; } cDev = 0;
          }
        }
      }
    }
    long cG, cD;
    long rawG, rawD;
    portENTER_CRITICAL(&muxEnc); rawG = encG; rawD = encD; portEXIT_CRITICAL(&muxEnc);
    cG = ECH_ENC ? rawD : rawG; cD = ECH_ENC ? rawG : rawD;
    cG *= SENS_ENC_G; cD *= SENS_ENC_D;
    cptG = cG; cptD = cD;
    static float angH[NV] = {0};
    float nvG = (cG - histG[iv]) * M_PAR_IMP / (NV * DT), nvD = (cD - histD[iv]) * M_PAR_IMP / (NV * DT);
    float rotCorps = (angle - angH[iv]) * 0.0174533f / (NV * DT);    // les encodeurs mesurent la roue PAR RAPPORT au corps
    histG[iv] = cG; histD[iv] = cD; angH[iv] = angle; iv = (iv + 1) % NV;
    vG += 0.15f * (nvG - vG); vD += 0.15f * (nvD - vD); jVG = vG; jVD = vD;
    float vRoues = (encGmort && !encDmort) ? vD : ((encDmort && !encGmort) ? vG : (vG + vD) * 0.5f);   // un encodeur en panne -> on prend l'autre
    float vEnc = vRoues + ROUE_M * 0.5f * rotCorps;     // vitesse au sol selon les encodeurs (lente, en retard)
    // encodeur en panne : son moteur tourne fort depuis 0,6 s et il ne compte RIEN
    { static float tG = 0, tD = 0; static long dG = 0, dD = 0;
      if (fabsf(pwmG) > 120) { tG += DT; } else { tG = 0; dG = cG; }
      if (fabsf(pwmD) > 120) { tD += DT; } else { tD = 0; dD = cD; }
      if (tG > 0.6f) { encGmort = (labs(cG - dG) < 3); tG = 0; dG = cG; }
      if (tD > 0.6f) { encDmort = (labs(cD - dD) < 3); tD = 0; dD = cD; } }
    // ---------- vitesse FUSIONNEE (astuce anti-jeu) : rapide = gyroscope + physique, lente = encodeurs ----------
    {
      static float vF = 0, thdP = 0;
      float thR = (angle - R.zero) * 0.0174533f, thdR = gyroP * 0.0174533f;
      if (etat == ARME && conduite == 0 && R.tv > 0.005f) {
        vF += IMU_A * sinf(thR) * DT - IMU_B * (thdR - thdP);
        vF += (vEnc - vF) * (DT / R.tv);
      } else vF = vEnc;
      thdP = thdR;
      vitesse = vF;
    }
    position += vitesse * DT;
    cap += gyroL * DT;
    float err = angle - R.zero;
    bool direct = (conduite == 1);

    // ---------- demandes de la page ----------
    if (demandeStop) {
      demandeStop = false; figureActive = -1; fIdx = -1; figureDemandee = -1; joyV = joyR = 0;
      etat = DESARME; verrou = true; armRestant = 0; tStable = 0; moteursStop(); raisonCoupure = 4;
      if (autoPhase >= 0) { autoPhase = -1; strcpy(autoMsg, "Auto-calibrage annule."); }
      if (diagPhase >= 0) { diagPhase = -1; strcpy(diagMsg, "Diagnostic annule."); }
    }
    if (demandeZero) { demandeZero = false; if (etat != ARME) { R.zero = angle; zeroCalib = angle; verrou = true; tStable = 0; aSauver = true; } }
    { static float zSauve = 0; static bool init = false; if (!init) { init = true; zSauve = R.zero; }
      if (etat != ARME && fabsf(R.zero - zSauve) > 0.3f) { zSauve = R.zero; aSauver = true; } }   // zero appris -> enregistre   // pas d'armement juste apres
    if (demandeArmer) { demandeArmer = false; verrou = false; }
    if (direct && etat != DESARME) { etat = DESARME; armRestant = 0; moteursStop(); }   // mode ROUES : jamais arme

    // ---------- securites (robot arme) ----------
    if (etat == ARME && erreursMPU > 10) { etat = DESARME; verrou = true; moteursStop(); bipsADonner = 5; fIdx = -1; figureActive = -1; raisonCoupure = 3; }
    if (etat == ARME && fabsf(err) > ANGLE_COUPURE) {
      etat = TOMBE; moteursStop(); fIdx = -1; figureActive = -1; bipsADonner = 2; raisonCoupure = 1;
      if (autoReglage) { R.kp *= 1.08f; R.kd *= 1.05f; borner(); strcpy(reglMsg, "Chute : je renforce le redressement."); }
    }

    // ---------- auto-calibrage COMPLET (etape 3) : robot au sol, desarme, tenu droit du bout des doigts ----------
    // trouve tout seul : quel driver va a quelle roue, le sens de chaque moteur, quel encodeur va a quelle roue,
    // le sens de chaque encodeur. Physique utilisee (le capteur doit etre regle : etapes 1 et 2) :
    //  - roue GAUCHE en avant -> le robot tourne a DROITE (rotation negative vue de dessus)
    //  - les deux roues en avant -> le corps bascule vers l'ARRIERE (reaction des moteurs)
    if (autoPhase >= 0) {
      static float tA = 0, yaw = 0, pitch = 0, y0 = 0, y1 = 0;
      static long g0 = 0, d0 = 0, rg[2] = {0, 0}, rd[2] = {0, 0};
      const float PA = 110;
      auto impulsion = [&](float vg, float vd, bool mesurePitch) -> bool {   // 0,3 s de poussee + 0,5 s d'attente
        if (tA == 0) { yaw = 0; pitch = 0; g0 = rawG; d0 = rawD; }
        tA += DT; yaw += gyroL * DT;
        if (tA < 0.3f) { moteur(0, vg); moteur(1, vd); if (mesurePitch) pitch += gyroP * DT; }
        else moteursStop();
        if (tA > 0.8f) { tA = 0; return true; }
        return false;
      };
      if (etat == ARME || direct) { autoPhase = -1; moteursStop(); }
      else switch (autoPhase) {
        case 0: if (!capteurOK) { autoPhase = -1; strcpy(autoMsg, "Fais d'abord les etapes 1 et 2 (capteur)."); break; }
                SENS_LACET = 1; tA = 0; autoPhase = 1; strcpy(autoMsg, "Moteur 1..."); break;
        case 1: if (impulsion(PA, 0, false)) { y0 = yaw; rg[0] = rawG - g0; rd[0] = rawD - d0; autoPhase = 2; strcpy(autoMsg, "Moteur 2..."); } break;
        case 2: if (impulsion(0, PA, false)) { y1 = yaw;  rg[1] = rawG - g0; rd[1] = rawD - d0;
                  if (fabsf(y0) < 2 || fabsf(y1) < 2) { autoPhase = -1; strcpy(autoMsg, "ECHEC : le robot n'a pas tourne. Les deux roues doivent toucher le sol, et les moteurs etre alimentes. Rien n'a ete change."); break; }
                  if ((y0 > 0) == (y1 > 0)) { SENS_MOT_D = -SENS_MOT_D; }   // les deux moteurs doivent pousser dans le meme sens
                  autoPhase = 3; strcpy(autoMsg, "Les deux moteurs...");
                } break;
        case 3: if (impulsion(PA, PA, true)) {
                  if (fabsf(pitch) < 0.3f) { autoPhase = -1; strcpy(autoMsg, "ECHEC : pas assez de mouvement. Tiens-le plus legerement (bout des doigts). Rien n'a ete enregistre."); break; }
                  if (pitch > 0) { SENS_MOT_G = -SENS_MOT_G; SENS_MOT_D = -SENS_MOT_D; }   // il a bascule en avant -> les roues reculaient
                  autoPhase = 4; strcpy(autoMsg, "Roue gauche ?");
                } break;
        case 4: if (impulsion(PA, 0, false)) {   // "gauche en avant" doit faire tourner a DROITE
                  if (fabsf(yaw) < 2) { autoPhase = -1; strcpy(autoMsg, "ECHEC : le robot n'a pas tourne. Recommence."); break; }
                  if (yaw > 0) { ECH_MOT ^= 1; int t = SENS_MOT_G; SENS_MOT_G = SENS_MOT_D; SENS_MOT_D = t; autoPhase = 4; strcpy(autoMsg, "Moteurs echanges, je verifie..."); break; }
                  rg[0] = rawG - g0; rd[0] = rawD - d0; autoPhase = 5; strcpy(autoMsg, "Roue droite ?");
                } break;
        case 5: if (impulsion(0, PA, false)) {
                  if (yaw < 2) { autoPhase = -1; strcpy(autoMsg, "ECHEC : la roue droite ne fait pas tourner a gauche. Verifie les fils du moteur droit."); break; }
                  rg[1] = rawG - g0; rd[1] = rawD - d0;
                  // encodeurs : celui qui bouge le plus pendant la roue gauche est l'encodeur gauche
                  long aG = labs(rg[0]) + labs(rd[1]), aD = labs(rd[0]) + labs(rg[1]);
                  ECH_ENC = (aD > aG) ? 1 : 0;
                  long dG = ECH_ENC ? rd[0] : rg[0], dD = ECH_ENC ? rg[1] : rd[1];
                  if (labs(dG) < 15 || labs(dD) < 15) {
                    snprintf(autoMsg, sizeof(autoMsg), "Moteurs regles. ECHEC encodeur %s : il ne compte pas (fils ? GPIO ? 3V3 ?).", labs(dG) < 15 ? (labs(dD) < 15 ? "G et D" : "GAUCHE") : "DROIT");
                    aSauver = true; autoPhase = -1; break;
                  }
                  SENS_ENC_G = dG > 0 ? 1 : -1; SENS_ENC_D = dD > 0 ? 1 : -1;
                  strcpy(autoMsg, "Sens OK. Mesure de la force de demarrage des roues...");
                  autoPhase = 6; tA = 0;
                } break;
        case 6: case 7: {   // ZONE MORTE : on monte doucement la puissance d'une roue jusqu'a ce qu'elle tourne
                  static long c0; static float pw;
                  long c = (autoPhase == 6) ? cG : cD;
                  if (tA == 0) { c0 = c; pw = 20; }
                  tA += DT; pw += 120.0f * DT;           // +120 PWM par seconde
                  if (autoPhase == 6) moteur(0, pw); else moteur(1, pw);
                  bool bouge = labs(c - c0) >= 6;
                  if (bouge || pw > 200) {
                    moteursStop();
                    float m = bouge ? 0.65f * pw : 55.0f;   // on compense 65 % du seuil (optimise en simulation : moins de vibration)
                    if (autoPhase == 6) R.mortG = m; else R.mortD = m;
                    tA = 0;
                    if (autoPhase == 6) autoPhase = 7;
                    else {
                      snprintf(autoMsg, sizeof(autoMsg), "Etape 3 OK : moteurs %s, encodeurs %s, demarrage G %.0f / D %.0f PWM. Tout est enregistre. Etape 4 : Autoriser l'armement.",
                               ECH_MOT ? "echanges" : "normaux", ECH_ENC ? "echanges" : "normaux", R.mortG / 0.65f, R.mortD / 0.65f);
                      aSauver = true; autoPhase = -1;
                    }
                  }
                } break;
      }
      if (autoPhase >= 0) continue;
      moteursStop();
    }

    // ---------- DIAGNOSTIC DES ROUES (robot desarme, ROUES EN L'AIR) ----------
    // chaque roue tourne 1,4 s a 160 PWM ; on mesure sa vitesse avec son encodeur.
    // -> roue qui ne tourne pas, encodeur muet ou a l'envers, batterie faible
    if (diagPhase >= 0) {
      static float tDg = 0; static long c0 = 0; static float vMes[2] = {0, 0};
      if (etat == ARME || autoPhase >= 0 || calPhase != 0) { diagPhase = -1; tDg = 0; moteursStop(); strcpy(diagMsg, "Diagnostic annule."); }
      else {
        int w = diagPhase;
        long c = w ? cD : cG;
        tDg += DT;
        if (tDg < 1.4f) {
          moteur(w, DIAG_PWM); moteur(1 - w, 0);
          if (w == 0) { pwmG = DIAG_PWM; pwmD = 0; } else { pwmD = DIAG_PWM; pwmG = 0; }
          if (tDg < 0.6f) c0 = c;                                   // on laisse la roue prendre sa vitesse
          vMes[w] = (c - c0) * M_PAR_IMP / max(tDg - 0.6f, 0.05f);
        } else moteursStop();
        if (tDg > 1.9f) {
          tDg = 0;
          if (w == 0) { diagPhase = 1; strcpy(diagMsg, "Roue droite..."); }
          else {
            diagPhase = -1;
            char tx[2][110]; int okN = 0; float somme = 0;
            for (int k = 0; k < 2; k++) {
              float v = vMes[k], pc = 100.0f * v / DIAG_VNOM;
              const char* nom = k ? "DROITE" : "GAUCHE";
              if (fabsf(v) < 0.03f) snprintf(tx[k], 110, "Roue %s : 0 -> NE TOURNE PAS (ou son encodeur %s est muet)", nom, k ? "25/26" : "32/33");
              else if (v < 0) snprintf(tx[k], 110, "Roue %s : %.2f m/s A L'ENVERS -> refais l'etape 3", nom, v);
              else { snprintf(tx[k], 110, "Roue %s : %.2f m/s (%.0f %%) %s", nom, v, pc, pc < 50 ? "FAIBLE" : "OK"); okN++; somme += pc; }
            }
            const char* bat = "";
            if (okN == 2 && somme / 2 < 70) bat = " BATTERIE FAIBLE probable (estimation) : recharge-la.";
            else if (okN == 2) bat = " Batterie et roues OK.";
            else if (okN == 0) bat = " Aucune roue : batterie branchee et chargee ? interrupteur ? fils B+ / B- des drivers ?";
            else if (okN == 1) bat = " Si la roue a tourne : encodeur (3V3, GND, signaux). Si elle n'a pas tourne : fils B+/B-, M+/M-, R_EN/L_EN de son driver.";
            snprintf(diagMsg, sizeof(diagMsg), "%s · %s.%s", tx[0], tx[1], bat);
          }
        }
        continue;
      }
    }

    bool actif = (etat == ARME) || direct;

    // ---------- consignes : figure ou joystick ----------
    float vVoulu = 0, rVoulu = 0;
    if (!actif) { fIdx = -1; figureActive = -1; figureDemandee = -1; }
    else {
      if (figureDemandee >= 0) { fIdx = figureDemandee; figureDemandee = -1; fEtape = 0; fInit = false; figureActive = fIdx; }
      if (fIdx >= 0) {
        const Figure& F = FIGURES[fIdx];
        if (fEtape >= F.n) { fIdx = -1; figureActive = -1; }
        else {
          const Etape& E = F.e[fEtape];
          if (!fInit) { fInit = true; fDepart = (E.type == 'A') ? position : ((E.type == 'T' || E.type == 'R' || E.type == 'C') ? capCible : 0); fTemps = 0; }
          fTemps += DT;
          float vFig = min(M.vmax, 0.35f), rFig = min(M.rmax, 120.0f);
          bool fini = false;
          if (E.type == 'A') {
            float fait = (position - fDepart) * (E.valeur >= 0 ? 1 : -1);
            float reste = fabsf(E.valeur) - fait;
            vVoulu = (E.valeur >= 0 ? 1 : -1) * constrain(reste * 1.2f, 0.0f, vFig);
            fini = reste < 0.02f && fabsf(vitesse) < 0.05f;
          } else if (E.type == 'T' || E.type == 'R') {   // R = rotation rapide (vitesse max du mode)
            float sg = (E.valeur >= 0 ? 1 : -1);
            float predit = capCible + rRef * 2.0f * M.tau;              // anticipe le retard du filtre de douceur
            float reste = fabsf(E.valeur) - (predit - fDepart) * sg;
            rVoulu = sg * constrain(reste * 2.0f, 0.0f, E.type == 'R' ? M.rmax : rFig);
            fini = (fabsf(E.valeur) - (capCible - fDepart) * sg) < 2.0f && fabsf(rRef) < 3.0f;
          } else if (E.type == 'C') {   // arc : avance et tourne en meme temps
            float sg = (E.valeur >= 0 ? 1 : -1);
            float predit = capCible + rRef * 2.0f * M.tau;
            float reste = fabsf(E.valeur) - (predit - fDepart) * sg;
            float rr = min(vFig / 0.35f * 57.29578f, rFig);
            float kR = constrain(reste / 20.0f, 0.0f, 1.0f);           // ralentit a la fin
            rVoulu = sg * rr * kR;
            vVoulu = (rr * kR) / 57.29578f * 0.35f;
            fini = (fabsf(E.valeur) - (capCible - fDepart) * sg) < 2.0f && fabsf(rRef) < 3.0f;
          } else { fini = fTemps >= E.valeur; }
          if (fini || fTemps > 25) { fEtape++; fInit = false; }
        }
      }
      if (fIdx < 0) {
        if (millis() - dernierJoy > 600) { joyV = 0; joyR = 0; }   // la page ne repond plus -> on s'arrete
        vVoulu = joyV * M.vmax;
        rVoulu = joyR * M.rmax;
      }
    }

    // ---------- douceur : filtre du 2e ordre (pas d'a-coups) ----------
    // RESERVE DE PUISSANCE : si les moteurs sont presque a fond en roulant (batterie faible, robot lourd),
    // on ralentit la consigne : il faut toujours garder de la force pour se rattraper
    { static float pwmMoy = 0; pwmMoy += (0.5f * fabsf(pwmG + pwmD) - pwmMoy) * (DT / 0.3f);
      reserve = constrain((pwmMoy - 0.62f * M.pwmMax) / (0.25f * M.pwmMax), 0.0f, 1.0f);
      if (etat != ARME) { pwmMoy = 0; reserve = 0; }
      reserveAff = reserve;
      vVoulu *= (1.0f - reserve); }
    float k = DT / M.tau;
    v1 += (vVoulu - v1) * k; vRef += (v1 - vRef) * k;
    r1 += (rVoulu - r1) * k; rRef += (r1 - rRef) * k;
    xCible += vRef * DT;
    jVR = vRef; jRR = rRef; jKM = kMort;
    capCible += rRef * DT;
    if (capCible - cap > 90.0f) capCible = cap + 90.0f; else if (capCible - cap < -90.0f) capCible = cap - 90.0f;   // coince : il "oublie" au-dela de 90 deg

    // ---------- robot DESARME (mode EQUILIBRE) : test moteurs + armement ----------
    if (!actif) {
      if (testCote >= 0 && millis() - dernierTest < 300) {
        moteur(testCote, (float)testPwm); moteur(1 - testCote, 0);
        if (testCote == 0) { pwmG = testPwm; pwmD = 0; } else { pwmD = testPwm; pwmG = 0; }
      } else { testCote = -1; moteursStop(); }
      // armement AUTOMATIQUE "au vol" : robot releve (a moins de 6 deg) pendant 0,5 s, puis il prend la main
      // a l'instant ou il passe par la verticale (a moins de 1,5 deg). Pas besoin de toucher le telephone.
      if (fabsf(err) > 30) verrou = false;            // robot couche : il pourra s'armer quand on le relevera
      if (!verrou && capteurOK && calPhase == 0 && mpuOK && erreursMPU == 0 && fabsf(err) < ANGLE_ARMEMENT && fabsf(gyroP) < 40) tStable += DT; else tStable = 0;
      armRestant = min(tStable / 0.5f, 1.0f);
      if (tStable > 0.05f) etat = ARMEMENT; else if (etat == ARMEMENT) etat = DESARME;
      if (tStable > 0.5f && fabsf(err) < 1.5f) {
        etat = ARME; tStable = 0; armRestant = 0; integ = 0; satT = 0; position = 0; xCible = 0; cap = 0; capCible = 0;
        v1 = vRef = r1 = rRef = 0; bipsADonner = 3; raisonCoupure = 0; tDepuisArme = 0;
      }
      continue;
    }

    // ---------- mode ROUES : le joystick et les figures pilotent les roues directement ----------
    if (direct) {
      if (testCote >= 0 && millis() - dernierTest < 300) {
        moteur(testCote, (float)testPwm); moteur(1 - testCote, 0);
        if (testCote == 0) { pwmG = testPwm; pwmD = 0; } else { pwmD = testPwm; pwmG = 0; }
        continue;
      }
      testCote = -1;
      float dv = rRef * 0.0174533f * VOIE_M * 0.5f;     // tourner a gauche : roue droite plus vite
      float tG = vRef - dv, tD = vRef + dv;
      float pG = FF_PWM * tG + KP_ROUE * (tG - vG);
      float pD = FF_PWM * tD + KP_ROUE * (tD - vD);
      if (fabsf(tG) > 0.005f) pG += (tG > 0 ? R.mort : -R.mort); else pG = 0;
      if (fabsf(tD) > 0.005f) pD += (tD > 0 ? R.mort : -R.mort); else pD = 0;
      pG = constrain(pG, -M.pwmMax, M.pwmMax); pD = constrain(pD, -M.pwmMax, M.pwmMax);
      moteur(0, pG); moteur(1, pD); pwmG = pG; pwmD = pD;
      continue;
    }

    // ---------- mode EQUILIBRE (robot arme) ----------
    // demarrage en douceur : pendant 1,5 s apres l'armement, puissance limitee (30 % -> 100 %)
    // et pas de retour a la position de depart (le temps qu'on lache le robot)
    tDepuisArme += DT;
    float doux = constrain(tDepuisArme / 1.5f, 0.0f, 1.0f);
    static float memX = 0;
    if (doux < 1.0f) { position = 0; xCible = 0; integ = 0; memX = 0; }
    memX = constrain(memX + (position - xCible) * DT, -3.0f / max(R.kix, 0.1f), 3.0f / max(R.kix, 0.1f));   // memoire de position (max 3 deg)
    // s'il a ete pousse loin, il ne cherche pas a revenir de plus de 25 cm (il "oublie" le reste)
    if (position - xCible > 0.25f) xCible = position - 0.25f; else if (position - xCible < -0.25f) xCible = position + 0.25f;
    static float vO = 0; if (R.fv > 0.1f) vO += (vitesse - vO) * constrain(6.2832f * R.fv * DT, 0.0f, 1.0f); else vO = vitesse;
    if (doux < 0.01f) vO = vitesse;
    float angleCible = -(R.kv * doux * (vO - vRef) + R.kx * (position - xCible) + R.kix * memX);
    if (vO > 0.1f) angleCible -= 3.0f * reserve; else if (vO < -0.1f) angleCible += 3.0f * reserve;   // trop vite pour ses moteurs : il se penche pour freiner
    // inclinaison max du mode (Douceur = 2,5 deg pour le verre d'eau) ; mais s'il part trop vite,
    // il a le droit de se pencher davantage pour freiner (sinon il s'emballe)
    float iMax = M.inclMax + max(0.0f, 7.0f - M.inclMax) * constrain((fabsf(vO - vRef) - 0.06f) / 0.12f, 0.0f, 1.0f);
    bool satCible = fabsf(angleCible) > iMax;
    angleCible = constrain(angleCible, -iMax, iMax);
    // ---------- APPRENTISSAGE DU ZERO : le robot trouve tout seul son vrai point d'equilibre ----------
    // s'il doit sans cesse se pencher pour rester sur place, c'est que le zero est decale -> on le deplace doucement
    if (doux >= 1.0f && fIdx < 0 && fabsf(vRef) < 0.02f && fabsf(rRef) < 20 && !satCible) {
      R.zero = constrain(R.zero + 0.4f * angleCible * DT, zeroCalib - 20.0f, zeroCalib + 20.0f);
    }
    float e = err - angleCible;
    jAC = angleCible;
    integ = constrain(integ + e * DT, -2.0f, 2.0f);
    static float gF = 0; gF += (gyroP - gF) * constrain(6.2832f * R.fg * DT, 0.0f, 1.0f);   // gyro filtre (anti-vibration)
    static float uPrec = 0;
    float kdEff = R.kd * (R.ks + (1.0f - R.ks) * constrain(fabsf(uPrec) / 40.0f, 0.0f, 1.0f));   // moteurs qui poussent a peine -> amortissement plus doux
    float u = R.kp * e + kdEff * gF + R.ki * integ;
    // ---------- VERIFICATION DU SENS au demarrage (0,35 premiere seconde) ----------
    // physique : quand les roues accelerent vers l'AVANT, le corps bascule vers l'ARRIERE (reaction du moteur).
    // si on observe l'inverse, les moteurs poussent dans le mauvais sens -> on inverse moteurs + encodeurs + rotation
    { static float cor = 0, absC = 0, exc = 0, gPrec = 0, uApp = 0; static int alertes = 0;
      if (tDepuisArme <= DT * 1.5f) { cor = 0; absC = 0; exc = 0; gPrec = gyroP; uApp = 0; }
      if (tDepuisArme > 0.05f && tDepuisArme < 0.5f) { float c = uApp * (gyroP - gPrec); cor += c; absC += fabsf(c); exc += fabsf(uApp) * DT; }
      gPrec = gyroP; uApp = 0.5f * (pwmG + pwmD);   // commande reellement appliquee au tour precedent
      if (tDepuisArme >= 0.5f && tDepuisArme < 0.5f + DT * 1.5f && exc > 3.0f) {
        if (cor > 0.6f * absC) alertes++; else alertes = 0;          // il faut 2 essais de suite pour etre sur
        if (alertes >= 2) {
          alertes = 0;
          SENS_MOT_G = -SENS_MOT_G; SENS_MOT_D = -SENS_MOT_D; SENS_ENC_G = -SENS_ENC_G; SENS_ENC_D = -SENS_ENC_D;
          etat = DESARME; verrou = true; moteursStop(); bipsADonner = 3; fIdx = -1; figureActive = -1; raisonCoupure = 7; aSauver = true;
          continue;
        }
      }
    }
    uPrec = u; jU = u;
    // v13 : cap plus calme — petite erreur de cap ignoree (si on ne demande pas de tourner) et gyro filtre
    static float gLf = 0; gLf += (gyroL - gLf) * 0.09f;              // ~15 Hz
    float eCap = capCible - cap;
    if (fabsf(rRef) < 2.0f && fIdx < 0) eCap = (eCap > R.bandeCap) ? eCap - R.bandeCap : ((eCap < -R.bandeCap) ? eCap + R.bandeCap : 0.0f);
    float uT = R.kc * eCap + R.kcd * (rRef - gLf);
    float lim = M.pwmMax * (0.55f + 0.45f * doux);   // au moins 55 % : sinon les roues (zone morte ~100 PWM) ne bougent pas au demarrage
    // PRIORITE A L'EQUILIBRE : la rotation n'utilise que la puissance qui reste (sinon il tombe en tournant vite)
    float margeT = constrain(lim - fabsf(u) - 0.5f * (R.mortG + R.mortD), 25.0f, 80.0f);
    uT = constrain(uT, -margeT, margeT);
    float g2 = u - uT, d2 = u + uT;   // tourner a gauche : roue droite plus vite
    // zone morte de CHAQUE roue compensee en douceur : sans ca, la roue ne bouge pas tant que la commande
    // n'a pas depasse ~70-100 PWM -> le robot "attend" puis part d'un coup (balancement + vibration)
    // v13 : rampe plus douce (25 PWM au lieu de 8) + ANTI-VIBRATION automatique : si les moteurs changent
    // de sens trop souvent (vibration rapide), la compensation est reduite toute seule, puis remonte doucement
    { static float tV = 0; static int nInv = 0; static float sPrec = 0;
      float sg = (u > 3) ? 1 : ((u < -3) ? -1 : sPrec);
      if (sg != sPrec) { nInv++; sPrec = sg; }
      tV += DT;
      if (tV >= 1.0f) { if (nInv > 12) kMort = max(0.3f, kMort * 0.85f); else if (nInv < 5) kMort = min(1.0f, kMort * 1.03f); tV = 0; nInv = 0; } }
    g2 += kMort * (R.mortG + R.mort) * constrain(g2 / R.rampe, -1.0f, 1.0f);
    d2 += kMort * (R.mortD + R.mort) * constrain(d2 / R.rampe, -1.0f, 1.0f);
    g2 = constrain(g2, -lim, lim); d2 = constrain(d2, -lim, lim);

    // ---------- AUTO-REGLAGE : le robot observe son comportement toutes les 2 s et corrige ses reglages ----------
    if (autoReglage) {
      static float tW = 0, maxE = 0, sumV = 0, sumE2 = 0; static int crG = 0, crE = 0, sG = 0, sE = 0, stables = 0;
      tW += DT; maxE = max(maxE, fabsf(e)); sumV += fabsf(vitesse) * DT; sumE2 += err * err * DT;
      int nG = gyroP > 15 ? 1 : (gyroP < -15 ? -1 : 0); if (nG && nG != sG) { crG++; sG = nG; }
      int nE = e > 1.0f ? 1 : (e < -1.0f ? -1 : 0);      if (nE && nE != sE) { crE++; sE = nE; }
      if (tW >= 2.0f) {
        float derive = fabsf(position - xCible);
        float rms = sqrtf(sumE2 / tW);
        Reglages dd;
        if (crG >= 14 && R.kd > dd.kd * 0.51f) { R.kp *= 0.96f; R.kd *= 0.88f; strcpy(reglMsg, "Tremblement : je baisse l'amortissement."); stables = 0; }
        else if (rms > 1.5f || (maxE > 3.0f && crE >= 3)) {
          if (R.kd < dd.kd * 1.59f) { R.kd *= 1.10f; strcpy(reglMsg, "Balancement : j'augmente l'amortissement."); }
          else { R.kp *= 0.95f; strcpy(reglMsg, "Balancement : je baisse un peu la force."); }
          stables = 0; }
        else if (maxE > 3.0f) { R.kp *= 1.08f; strcpy(reglMsg, "Trop mou : j'augmente la force de redressement."); stables = 0; }
        else if (sumV / tW > 0.12f || derive > 0.4f) {
          R.kv = R.kv < 1 ? 3.0f : R.kv * 1.15f; R.kx = R.kx < 1 ? 2.0f : R.kx * 1.15f;
          strcpy(reglMsg, "Il part en roulant : je renforce le maintien sur place."); stables = 0;
        } else {
          stables++;
          if (stables == 3) { aSauver = true; strcpy(reglMsg, "Stable ! Reglages enregistres automatiquement."); }
          else if (stables < 3) strcpy(reglMsg, "Stable, j'observe encore...");
        }
        borner();
        tW = 0; maxE = 0; sumV = 0; sumE2 = 0; crG = 0; crE = 0;
      }
    }

    // securite "toupie" : il tourne sur lui-meme sans qu'on le demande -> un moteur est a l'envers
    { static float tToupie = 0;
      bool opposes = vG * vD < 0 && fabsf(vG) > 0.15f && fabsf(vD) > 0.15f;   // une roue avance, l'autre recule
      if (fabsf(gyroL) > 120 && opposes && fabsf(rRef) < 15 && fabsf(r1) < 15 && fIdx < 0) tToupie += DT; else tToupie = 0;
      if (tToupie > 0.3f) { tToupie = 0; etat = DESARME; verrou = true; moteursStop(); bipsADonner = 4; fIdx = -1; figureActive = -1; raisonCoupure = 5; continue; } }
    // securite emballement (ex. roues en l'air) : pleine puissance > 1 s ou vitesse folle -> coupure
    if (doux >= 1.0f && fabsf(u) >= M.pwmMax * 0.97f) satT += DT; else satT = 0;
    // ---------- VERIFICATION DES ENCODEURS (prudente) ----------
    // quand un moteur pousse fort, sa roue ACCELERE dans le sens de la poussee (mesure 30 ms plus tard).
    // Les journaux d'Aboubacar montraient l'inverse 95 % du temps -> encodeurs a l'envers -> le robot s'emballe.
    // On ne corrige que si c'est net sur BEAUCOUP de mesures et pour les DEUX roues.
    { static float hp[2][4], hv[2][4]; static int k = 0, n = 0; static int ok[2] = {0, 0}, bad[2] = {0, 0}; static float tPrec = 0;
      if (tDepuisArme < tPrec) { n = 0; } tPrec = tDepuisArme;   // les comptes continuent d'un essai a l'autre
      if (++k >= (int)(0.01f / DT)) { k = 0;
        int j = n % 4;
        for (int w = 0; w < 2; w++) {
          float p = w ? pwmD : pwmG, v = w ? vD : vG;
          if (n >= 3) { int i0 = (n - 3) % 4; float a = v - hv[w][i0];
            if (fabsf(hp[w][i0]) > 150 && fabsf(a) > 0.02f) { if ((hp[w][i0] > 0) == (a > 0)) ok[w]++; else bad[w]++; } }
          hp[w][j] = p; hv[w][j] = v;
        }
        n++;
      }
      int tot0 = ok[0] + bad[0], tot1 = ok[1] + bad[1];
      if (tot0 >= 80 && tot1 >= 80) {
        bool invG = bad[0] > 6 * ok[0], invD = bad[1] > 6 * ok[1];
        bool bonG = ok[0] > 3 * bad[0], bonD = ok[1] > 3 * bad[1];
        if ((invG && invD) || (invG && bonD) || (invD && bonG)) {   // les deux a l'envers, ou un seul (l'autre etant net)
          if (invG) SENS_ENC_G = -SENS_ENC_G;
          if (invD) SENS_ENC_D = -SENS_ENC_D;
          etat = DESARME; verrou = true; moteursStop(); bipsADonner = 3; fIdx = -1; figureActive = -1; raisonCoupure = 6; aSauver = true;
          ok[0] = ok[1] = bad[0] = bad[1] = 0;
          continue;
        }
        ok[0] = ok[1] = bad[0] = bad[1] = 0;
      }
    }
    // BLOQUE : un moteur pousse tres fort depuis 2 s mais aucune roue ne bouge et le robot ne bascule pas
    // (contre un mur, tenu, roue coincee, moteur debranche) -> on coupe pour proteger moteurs et drivers
    { static float tBloc = 0;
      if (max(fabsf(pwmG), fabsf(pwmD)) >= 200 && fabsf(vG) < 0.02f && fabsf(vD) < 0.02f && fabsf(gyroP) < 30) tBloc += DT; else tBloc = 0;
      if (tBloc > 2.0f) { tBloc = 0; etat = DESARME; verrou = true; moteursStop(); bipsADonner = 4; fIdx = -1; figureActive = -1; raisonCoupure = 9; continue; } }
    // les DEUX roues ne tournent pas alors que les moteurs poussent fort : batterie vide ou debranchee
    if (encGmort && encDmort) {
      etat = DESARME; verrou = true; moteursStop(); bipsADonner = 5; fIdx = -1; figureActive = -1; raisonCoupure = 8;
      encGmort = encDmort = false; continue;
    }
    if (satT > 2.5f || fabsf(vitesse) > M.vmax + 1.0f) {
      etat = DESARME; verrou = true; moteursStop(); bipsADonner = 4; satT = 0; fIdx = -1; figureActive = -1; raisonCoupure = 2;
      continue;
    }
    moteur(0, g2); moteur(1, d2);
    pwmG = g2; pwmD = d2;
  }
}
void journaliser(float angleCibleJ, float uJ) {   // appele 100 fois par seconde par la tache de controle
  static uint32_t t0 = 0;
  if (jN == 0) t0 = millis();
  Ligne& L = journal[(jDebut + jN) % NJ];
  L.t = (uint32_t)(millis() - t0); L.a = (int16_t)((angle - R.zero) * 100); L.g = (int16_t)(gyroP * 10); L.c = (int16_t)(angleCibleJ * 100);
  L.u = (int16_t)uJ; L.v = (int16_t)(vitesse * 1000); L.x = (int16_t)(position * 1000); L.pg = (int16_t)pwmG; L.pd = (int16_t)pwmD;
  L.cg = (int16_t)(jVG * 1000); L.cd = (int16_t)(jVD * 1000); L.e = (uint8_t)(etat * 10 + raisonCoupure); L.vr = (int16_t)(jVR * 1000); L.rr = (int16_t)jRR; L.km = (uint8_t)(jKM * 100);
  if (jN < NJ) jN++; else jDebut = (jDebut + 1) % NJ;
}

// ======================= PAGE WEB =======================
#include "page.h"   // la page web est dans page.h

void envoyerJSON(const String& s) { serveur.send(200, "application/json", s); }
float argF(const char* n, float def) { return serveur.hasArg(n) ? serveur.arg(n).toFloat() : def; }
void envoyerTelemetrie() {
  char b[1500];
  snprintf(b, sizeof(b), "{\"a\":%.2f,\"v\":%.3f,\"x\":%.3f,\"pg\":%.0f,\"pd\":%.0f,\"e\":%d,\"m\":%d,\"f\":%d,\"k\":%d,\"o\":%d,\"cg\":%ld,\"cd\":%ld,\"c\":%.1f,\"d\":%d,\"w\":%.1f,\"rc\":%d,\"au\":%d,\"am\":\"%s\",\"ar\":%d,\"rm\":\"%s\",\"cp\":%d,\"cm\":\"%s\",\"lp\":%u,\"co\":%d,\"em\":%d,\"dp\":%d,\"dm\":\"%s\",\"rs\":%d,\"ver\":\"%s\",\"jv\":%.2f,\"jr\":%.2f,\"km\":%d}",
           (float)(angle - R.zero), (float)vitesse, (float)position, (float)pwmG, (float)pwmD, (int)etat, (int)modeActif,
           (int)figureActive, (int)verrou, (int)(mpuOK && erreursMPU == 0), (long)cptG, (long)cptD, (float)cap, (int)conduite, (float)armRestant, (int)raisonCoupure, (int)autoPhase, autoMsg, (int)autoReglage, reglMsg, (int)calPhase, calMsg, (unsigned)lpMax, (int)capteurOK, (int)encGmort + 2 * (int)encDmort, (int)diagPhase, diagMsg, (int)(reserveAff * 100), VERSION, (float)joyV, (float)joyR, (int)(jKM * 100));
  envoyerJSON(b);
}
void envoyerCfg() {
  char b[700];
  Reglages d;
  snprintf(b, sizeof(b), "{\"dkp\":%.1f,\"dkd\":%.2f,\"dkv\":%.2f,\"dkx\":%.2f,\"fg\":%.0f,\"tv\":%.2f,\"ks\":%.2f,\"kix\":%.1f,\"ta\":%.2f,\"fv\":%.1f,\"kp\":%.1f,\"kd\":%.2f,\"ki\":%.1f,\"kv\":%.2f,\"kx\":%.2f,\"kc\":%.2f,\"kcd\":%.2f,\"mort\":%.0f,\"mortG\":%.0f,\"mortD\":%.0f,"
           "\"angle\":%d,\"mg\":%d,\"md\":%d,\"eg\":%d,\"ed\":%d,\"lacet\":%d,\"ar\":%d,\"xm\":%d,\"xe\":%d}",
           d.kp, d.kd, d.kv, d.kx, R.fg, R.tv, R.ks, R.kix, R.ta, R.fv, R.kp, R.kd, R.ki, R.kv, R.kx, R.kc, R.kcd, R.mort, R.mortG, R.mortD, (int)SENS_ANGLE, (int)SENS_MOT_G, (int)SENS_MOT_D, (int)SENS_ENC_G, (int)SENS_ENC_D, (int)SENS_LACET, (int)autoReglage, ECH_MOT ? -1 : 1, ECH_ENC ? -1 : 1);
  envoyerJSON(b);
}

void sauver() {
  prefs.putFloat("kp", R.kp); prefs.putFloat("kd", R.kd); prefs.putFloat("ki", R.ki); prefs.putFloat("kv", R.kv);
  prefs.putFloat("kx", R.kx); prefs.putFloat("kc", R.kc); prefs.putFloat("kcd", R.kcd); prefs.putFloat("zero", R.zero); prefs.putFloat("zc", zeroCalib);
  prefs.putFloat("mort", R.mort); prefs.putFloat("mG", R.mortG); prefs.putFloat("mD", R.mortD); prefs.putFloat("fg", R.fg); prefs.putFloat("tv", R.tv); prefs.putFloat("ks", R.ks); prefs.putFloat("kix", R.kix); prefs.putFloat("ta", R.ta); prefs.putFloat("qa", R.qa); prefs.putFloat("fv", R.fv); prefs.putInt("mode", modeActif);
  prefs.putInt("sA", SENS_ANGLE); prefs.putInt("sMG", SENS_MOT_G); prefs.putInt("sMD", SENS_MOT_D);
  prefs.putInt("xM", ECH_MOT); prefs.putInt("xE", ECH_ENC);
  prefs.putInt("sEG", SENS_ENC_G); prefs.putInt("sED", SENS_ENC_D); prefs.putInt("sL", SENS_LACET);
  prefs.putBytes("up", UP, sizeof(UP)); prefs.putBytes("av", AV, sizeof(AV)); prefs.putInt("v3", 3); prefs.putInt("v4", 4); prefs.putInt("cal", capteurOK ? 1 : 0);
}
void charger() {
  R.kp = prefs.getFloat("kp", R.kp); R.kd = prefs.getFloat("kd", R.kd); R.ki = prefs.getFloat("ki", R.ki);
  R.kv = prefs.getFloat("kv", R.kv); R.kx = prefs.getFloat("kx", R.kx); R.kc = prefs.getFloat("kc", R.kc);
  R.kcd = prefs.getFloat("kcd", R.kcd); R.zero = prefs.getFloat("zero", R.zero); zeroCalib = prefs.getFloat("zc", R.zero); R.mort = prefs.getFloat("mort", R.mort); R.mortG = prefs.getFloat("mG", R.mortG); R.mortD = prefs.getFloat("mD", R.mortD); R.fg = prefs.getFloat("fg", R.fg); R.tv = prefs.getFloat("tv", R.tv); R.ks = prefs.getFloat("ks", R.ks); R.kix = prefs.getFloat("kix", R.kix);
  R.ta = constrain(prefs.getFloat("ta", R.ta), 0.1f, 5.0f); R.qa = constrain(prefs.getFloat("qa", R.qa), 200.0f, 100000.0f); R.fv = constrain(prefs.getFloat("fv", R.fv), 0.0f, 20.0f);
  modeActif = constrain(prefs.getInt("mode", 0), 0, 2);
  SENS_ANGLE = prefs.getInt("sA", 1) < 0 ? -1 : 1; SENS_MOT_G = prefs.getInt("sMG", 1) < 0 ? -1 : 1;
  ECH_MOT = prefs.getInt("xM", 0) ? 1 : 0; ECH_ENC = prefs.getInt("xE", 0) ? 1 : 0;
  SENS_MOT_D = prefs.getInt("sMD", -1) < 0 ? -1 : 1; SENS_ENC_G = prefs.getInt("sEG", 1) < 0 ? -1 : 1;
  SENS_ENC_D = prefs.getInt("sED", 1) < 0 ? -1 : 1; SENS_LACET = prefs.getInt("sL", 1) < 0 ? -1 : 1;
  if (prefs.getInt("v8s", 0) != 1) {   // version 8, sur le robot d'Aboubacar seulement (deja en version 5+) :
    if (prefs.getInt("v5s", 0) == 1) {   // "gauche +" faisait reculer le moteur DROIT, "droit +" avancer le GAUCHE
      ECH_MOT = 1; SENS_MOT_G = -1; SENS_MOT_D = -1;
      prefs.putInt("xM", 1); prefs.putInt("sMG", -1); prefs.putInt("sMD", -1);
    }
    prefs.putInt("v8s", 1); prefs.putInt("v5s", 1);
  }
  if (prefs.getInt("v5s", 0) != 1) {   // version 5 : les sens trouves par Aboubacar (G +, D inverse, encodeurs +, rotation +)
    SENS_MOT_G = 1; SENS_MOT_D = -1; SENS_ENC_G = 1; SENS_ENC_D = 1; SENS_LACET = 1;
    prefs.putInt("sMG", 1); prefs.putInt("sMD", -1); prefs.putInt("sEG", 1); prefs.putInt("sED", 1); prefs.putInt("sL", 1);
    prefs.putInt("v5s", 1);
  }
  if (prefs.getInt("v4", 0) != 4 || prefs.getInt("v13g", 0) != 1) {   // nouvelle version : on repart des nouvelles valeurs calculees
    prefs.putInt("v9g", 1); prefs.putInt("v12g", 1); prefs.putInt("v13g", 1);   // v12 : les curseurs avaient ete mis au minimum (Kp 12 au lieu de 59) -> on revient aux bonnes valeurs
    Reglages d; R.kp = d.kp; R.kd = d.kd; R.kv = d.kv; R.kx = d.kx; R.mort = d.mort; R.ki = 0;
    R.fg = d.fg; R.tv = d.tv; R.ks = d.ks; R.kix = d.kix;
    prefs.putInt("v4", 4);
  }
  if (prefs.getInt("v3", 0) == 3) {   // orientation du MPU deja reglee (procedure capteur) : on la garde
    float u[3], f[3];
    if (prefs.getBytes("up", u, sizeof(u)) == sizeof(u) && prefs.getBytes("av", f, sizeof(f)) == sizeof(f)) {
      for (int k = 0; k < 3; k++) { UP[k] = u[k]; AV[k] = f[k]; }
      AXE[0] = UP[1] * AV[2] - UP[2] * AV[1]; AXE[1] = UP[2] * AV[0] - UP[0] * AV[2]; AXE[2] = UP[0] * AV[1] - UP[1] * AV[0];
      capteurOK = prefs.getInt("cal", 0) == 1;
    }
  }
}

void routesWeb() {
  serveur.on("/", []() { serveur.send_P(200, "text/html", PAGE); });
  serveur.on("/t", []() { envoyerTelemetrie(); });
  serveur.on("/j", []() {   // joystick + reponse avec la telemetrie (une seule requete)
    joyV = constrain(argF("v", 0), -1.0f, 1.0f); joyR = constrain(argF("r", 0), -1.0f, 1.0f);
    dernierJoy = millis(); envoyerTelemetrie();
  });
  serveur.on("/mt", []() {  // test moteur : c = 0 gauche / 1 droit, p = -200..200 (robot desarme seulement)
    if (etat != ARME) { testCote = constrain((int)argF("c", 0), 0, 1); testPwm = constrain((int)argF("p", 0), -200, 200); dernierTest = millis(); }
    envoyerTelemetrie();
  });
  serveur.on("/sens", []() {
    String n = serveur.hasArg("n") ? serveur.arg("n") : String("");
    if (etat != ARME) {
      if (n == "angle") SENS_ANGLE = -SENS_ANGLE; else if (n == "mg") SENS_MOT_G = -SENS_MOT_G;
      else if (n == "md") SENS_MOT_D = -SENS_MOT_D; else if (n == "eg") SENS_ENC_G = -SENS_ENC_G;
      else if (n == "ed") SENS_ENC_D = -SENS_ENC_D; else if (n == "lacet") SENS_LACET = -SENS_LACET;
      else if (n == "xm") ECH_MOT ^= 1; else if (n == "xe") ECH_ENC ^= 1;
    }
    envoyerCfg();
  });
  serveur.on("/m", []() { modeActif = constrain((int)argF("n", 0), 0, 2); serveur.send(200, "text/plain", "ok"); });
  serveur.on("/f", []() { int n = (int)argF("n", -1); if (n >= 0 && n < NB_FIG && (etat == ARME || conduite == 1)) figureDemandee = n; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/arm", []() { demandeArmer = true; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/diag", []() { if (etat != ARME && autoPhase < 0 && diagPhase < 0) { strcpy(diagMsg, "Roue gauche..."); diagPhase = 0; } envoyerTelemetrie(); });
  serveur.on("/auto", []() { if (etat != ARME && conduite == 0 && autoPhase < 0 && diagPhase < 0) { strcpy(autoMsg, "Demarrage..."); autoPhase = 0; } serveur.send(200, "text/plain", "ok"); });
  serveur.on("/sym", []() {   // boutons "symptomes" : 0 tremble, 1 se balance, 2 tombe mollement, 3 part en roulant, 4 trop brutal
    int n = (int)argF("n", -1);
    if (n == 0) { R.kp *= 0.90f; R.kd *= 0.85f; }
    else if (n == 1) { R.kd *= 1.15f; }
    else if (n == 2) { R.kp *= 1.12f; R.kd *= 1.05f; }
    else if (n == 3) { R.kv = R.kv < 1 ? 3.0f : R.kv * 1.25f; R.kx = R.kx < 1 ? 2.0f : R.kx * 1.25f; }
    else if (n == 4) { R.kv *= 0.8f; R.kx *= 0.8f; }
    borner();
    envoyerCfg();
  });
  serveur.on("/autoreg", []() { autoReglage = argF("on", 0) > 0.5f; if (autoReglage) borner(); strcpy(reglMsg, autoReglage ? "Auto-reglage actif : fais-le rouler doucement." : ""); envoyerCfg(); });
  serveur.on("/update", HTTP_GET, []() { serveur.send_P(200, "text/html", PAGE_OTA); });
  serveur.on("/update", HTTP_POST, []() {
    bool ok = !Update.hasError();
    serveur.sendHeader("Connection", "close");
    serveur.send(200, "text/plain", ok ? "OK : mise a jour reussie, le robot redemarre." : "ERREUR : mise a jour ratee. Utilise le fichier 3-robot-equilibre-OTA-wifi.bin");
    delay(600);
    if (ok) ESP.restart(); else otaEnCours = false;
  }, []() {
    HTTPUpload& up = serveur.upload();
    if (up.status == UPLOAD_FILE_START) { otaEnCours = true; delay(20); moteursStop(); Update.begin(UPDATE_SIZE_UNKNOWN); }
    else if (up.status == UPLOAD_FILE_WRITE) { if (Update.write(up.buf, up.currentSize) != up.currentSize) { /* erreur gardee par Update */ } }
    else if (up.status == UPLOAD_FILE_END) { Update.end(true); }
    else if (up.status == UPLOAD_FILE_ABORTED) { Update.abort(); otaEnCours = false; }
  });
  serveur.on("/pre", []() {   // 0 = reglages par defaut, 1 = prudent (si ca tremble)
    if ((int)argF("n", 0) == 1) { R.kp = KP_DEF * 0.8f; R.kd = KD_DEF * 0.7f; R.ki = 0; R.kv = KV_DEF * 0.8f; R.kx = KX_DEF * 0.6f; R.mort = 0; }
    else { Reglages d; R.kp = d.kp; R.kd = d.kd; R.ki = d.ki; R.kv = d.kv; R.kx = d.kx; R.kc = d.kc; R.kcd = d.kcd; R.mort = d.mort; R.fg = d.fg; R.ks = d.ks; R.ta = d.ta; R.qa = d.qa; R.fv = d.fv; R.tv = d.tv; R.kix = d.kix; }
    envoyerCfg();
  });
  serveur.on("/cond", []() { int n = constrain((int)argF("n", 0), 0, 1); if (n != conduite) { demandeStop = true; conduite = n; } serveur.send(200, "text/plain", "ok"); });
  serveur.on("/s", []() { demandeStop = true; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/log", []() {   // journal du dernier essai en CSV (a ouvrir dans un tableur ou a envoyer a Claude)
    String out; out.reserve(120 * jN + 300);
    out += "t_ms,angle_deg,gyro_dps,consigne_deg,commande,vitesse_mps,position_m,pwmG,pwmD,vG_mps,vD_mps,etat,kp,kd,mode,version,vref_mps,rref_dps,comp_zone_morte_pct,mortG,mortD\n";
    char fin[60]; snprintf(fin, sizeof(fin), ",%.1f,%.2f,%d,%s", (float)R.kp, (float)R.kd, (int)modeActif, VERSION);
    static const char* ETATS[] = {"desarme", "armement", "ARME", "tombe"};
    static const char* RAISONS[] = {"", "-chute", "-emballement", "-MPU perdu", "-STOP", "-toupie", "-encodeur corrige", "-sens moteurs corrige", "-roues sans force", "-bloque"};
    int n = jN, d = jDebut;
    for (int i = 0; i < n; i++) {
      const Ligne& L = journal[(d + i) % NJ]; char b[140];
      int et = constrain(L.e / 10, 0, 3), ra = constrain(L.e % 10, 0, 9);
      snprintf(b, sizeof(b), "%lu,%.2f,%.1f,%.2f,%d,%.3f,%.3f,%d,%d,%.3f,%.3f,%s%s", (unsigned long)L.t, L.a / 100.0f, L.g / 10.0f, L.c / 100.0f, L.u, L.v / 1000.0f, L.x / 1000.0f, L.pg, L.pd, L.cg / 1000.0f, L.cd / 1000.0f, ETATS[et], ra ? RAISONS[ra] : "");
      out += b; out += fin;
      snprintf(b, sizeof(b), ",%.3f,%d,%d,%.0f,%.0f\n", L.vr / 1000.0f, L.rr, L.km, (float)R.mortG, (float)R.mortD); out += b;
    }
    serveur.sendHeader("Content-Disposition", "attachment; filename=journal-robot.csv");
    serveur.send(200, "text/csv", out);
  });
  serveur.on("/zero", []() { demandeZero = true; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/save", []() { sauver(); bipsADonner = 1; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/p", []() {
    R.kp = argF("kp", R.kp); R.kd = argF("kd", R.kd); R.ki = argF("ki", R.ki); R.kv = argF("kv", R.kv);
    R.kx = argF("kx", R.kx); R.kc = argF("kc", R.kc); R.kcd = argF("kcd", R.kcd); R.mort = argF("mort", R.mort);
    R.mortG = constrain(argF("mortG", R.mortG), 0.0f, 150.0f); R.mortD = constrain(argF("mortD", R.mortD), 0.0f, 150.0f);
    R.fg = constrain(argF("fg", R.fg), 5.0f, 100.0f);
    R.tv = constrain(argF("tv", R.tv), 0.0f, 1.0f); R.ta = constrain(argF("ta", R.ta), 0.1f, 5.0f); R.qa = constrain(argF("qa", R.qa), 200.0f, 100000.0f); R.fv = constrain(argF("fv", R.fv), 0.0f, 20.0f); R.rampe = constrain(argF("rampe", R.rampe), 4.0f, 80.0f); R.bandeCap = constrain(argF("bandeCap", R.bandeCap), 0.0f, 15.0f); R.ks = constrain(argF("ks", R.ks), 0.2f, 1.0f); R.kix = constrain(argF("kix", R.kix), 0.0f, 20.0f);
    serveur.send(200, "text/plain", "ok");
  });
  serveur.on("/cfg", []() { envoyerCfg(); });
  serveur.on("/cal", []() {   // procedure capteur : e=1 robot droit, e=2 robot penche en avant
    int e = (int)argF("e", 0);
    if (etat == ARME) strcpy(calMsg, "Arrete d'abord le robot (STOP).");
    else if (e == 1) { strcpy(calMsg, "Mesure... ne bouge pas."); calPhase = 1; }
    else if (e == 2) { if (calPhase == 2) { strcpy(calMsg, "Mesure... ne bouge pas."); calPhase = 3; } else strcpy(calMsg, "Fais d'abord l'etape 1."); }
    envoyerTelemetrie();
  });
  serveur.onNotFound([]() { serveur.send(404, "text/plain", "?"); });
}

// ======================= SETUP / LOOP =======================
void bip(int n, int ms) { for (int i = 0; i < n; i++) { digitalWrite(PIN_BUZZ, HIGH); delay(ms); digitalWrite(PIN_BUZZ, LOW); delay(ms); } }

void setup() {
  pwmInit(); moteursStop();                 // moteurs a l'arret avant tout
  pinMode(PIN_BUZZ, OUTPUT); digitalWrite(PIN_BUZZ, LOW);
  Serial.begin(115200); delay(200);
  Serial.println("\n=== ROBOT AUTO-EQUILIBRE ===");

  prefs.begin("robot", false); charger();

  pinMode(ENC_G_A, INPUT_PULLUP); pinMode(ENC_G_B, INPUT_PULLUP);
  pinMode(ENC_D_A, INPUT_PULLUP); pinMode(ENC_D_B, INPUT_PULLUP);
  etG = (digitalRead(ENC_G_A) << 1) | digitalRead(ENC_G_B);
  etD = (digitalRead(ENC_D_A) << 1) | digitalRead(ENC_D_B);
  attachInterrupt(digitalPinToInterrupt(ENC_G_A), isrG, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_G_B), isrG, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_D_A), isrD, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_D_B), isrD, CHANGE);

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  scanI2C();
  mpuOK = mpuInit();
  if (!mpuOK) { Serial.println("MPU-6050 PAS TROUVE : verifie SDA 21, SCL 22, 3V3, GND. Le robot NE S'ARMERA PAS."); bip(5, 150); }
  else {
    Serial.println("MPU OK. Calibrage du gyroscope : ne bouge pas le robot...");
    calibrerGyro();
    float a[3], g[3]; if (mpuLire(a, g)) angle = atan2f(-dot3(a, AV), dot3(a, UP)) * 57.29578f * SENS_ANGLE;
    bip(1, 120);
  }

  WiFi.mode(WIFI_AP);
  bool apOK = WiFi.softAP(WIFI_NOM, WIFI_MDP, 6);   // canal 6
  Serial.println(apOK ? "Point d'acces Wi-Fi demarre." : "ERREUR : le point d'acces Wi-Fi n'a pas demarre !");
  routesWeb(); serveur.begin();
  Serial.print("Wi-Fi : "); Serial.print(WIFI_NOM); Serial.print("  ->  http://"); Serial.println(WiFi.softAPIP());

  xTaskCreatePinnedToCore(tacheControle, "controle", 4096, NULL, 5, NULL, 1);
}

void loop() {
  serveur.handleClient();
  if (aSauver) { aSauver = false; sauver(); }
  if (bipsADonner > 0) { int n = bipsADonner; bipsADonner = 0; bip(n, 70); }
  static uint32_t t = 0;
  if (millis() - t > 500) {   // infos dans le moniteur serie
    t = millis();
    static uint32_t tw = 0;
    if (millis() - tw > 5000) { tw = millis();
      Serial.printf("[Wi-Fi] %s  mot de passe %s  ->  http://%s   (telephones connectes : %d)   MPU : %s\n",
                    WIFI_NOM, WIFI_MDP, WiFi.softAPIP().toString().c_str(), WiFi.softAPgetStationNum(), mpuOK ? "OK" : "PAS TROUVE"); }
    Serial.printf("etat %d  angle %6.2f  vitesse %5.2f  pos %5.2f  cap %6.1f  PWM G %4.0f D %4.0f\n",
                  (int)etat, (float)(angle - R.zero), (float)vitesse, (float)position, (float)cap, (float)pwmG, (float)pwmD);
  }
  delay(1);
}
