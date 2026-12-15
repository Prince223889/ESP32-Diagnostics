/*
  ROBOT AUTO-EQUILIBRE — code complet
  ESP32 DevKit · 2 x BTS7960 · MPU-6050 · 2 encodeurs REV · moteurs REV HD Hex (5:1 + 3:1) · batterie 2S

  - Equilibre : 3 boucles (angle, vitesse, position) + boucle de cap (rotation) au gyroscope
  - MISE A JOUR PAR WI-FI : page http://192.168.4.1/update (fichier 3-...-OTA-wifi.bin), plus besoin de PC
  - Armement automatique : releve le robot droit et tiens-le immobile 1 s
  - Auto-reglage : le robot ajuste lui-meme ses reglages pendant qu'il roule
  - Pilotage par page web : connecte ton telephone au Wi-Fi "Robot-Equilibre" (mot de passe 12345678)
    puis ouvre http://192.168.4.1
  - Modes : Normal, Douceur (verre d'eau), Sport
  - Figures : tour 360°, aller-retour, carre, danse, slalom
  - Reglages PID modifiables depuis la page et enregistres dans la memoire (restent apres extinction)
  - Securites : armement quand le robot est droit, coupure au-dela de 40°, arret si la page ne repond plus

  AUCUNE bibliotheque a installer : tout vient avec la carte ESP32 dans l'IDE Arduino.

  Les SENS (moteurs, encodeurs, angle, rotation) se reglent depuis la page web, rubrique « Sens ».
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
volatile int SENS_MOT_D = 1;   // PWM positif = roue droite vers l'AVANT
volatile int SENS_ENC_G = 1;   // le compteur gauche doit MONTER quand la roue va en AVANT
volatile int SENS_ENC_D = 1;   // le compteur droit doit MONTER quand la roue va en AVANT
volatile int SENS_LACET = 1;   // tourner a GAUCHE doit donner une vitesse de rotation POSITIVE

// ======================= ROBOT =======================
const float IMP_TOUR   = 423.0;          // impulsions par tour de roue (5:1 + 3:1)
const float ROUE_M     = 0.090;          // diametre roue (m)
const float M_PAR_IMP  = 3.14159265f * ROUE_M / IMP_TOUR;
const float VOIE_M     = 0.30;           // distance entre les 2 roues (m) environ
const float DT         = 0.005f;         // boucle a 200 Hz
const int   PWM_FREQ   = 20000, PWM_BITS = 8;
const float ANGLE_COUPURE = 40.0f;       // degres
const float ANGLE_ARMEMENT = 6.0f;       // degres : le robot s'arme tout seul s'il est tenu a moins de 6 deg du zero pendant 1 s

const char* WIFI_NOM = "Robot-Equilibre";
const char* WIFI_MDP = "12345678";

// ======================= REGLAGES (modifiables depuis la page, sauvegardes) =======================
struct Reglages {
  float kp = 133.0f;   // PWM par degre
  float kd = 4.5f;     // PWM par degre/s
  float ki = 0.0f;     // PWM par degre*s
  float kv = 11.5f;    // degres d'inclinaison par m/s d'erreur de vitesse
  float kx = 5.7f;     // degres d'inclinaison par m d'erreur de position
  float kc = 3.0f;     // PWM par degre d'erreur de cap (rotation)
  float kcd = 0.6f;    // PWM par degre/s d'erreur de vitesse de rotation
  float zero = 0.0f;   // angle d'equilibre (calibre)
  float mort = 20.0f;  // zone morte moteur (PWM ajoute pour vaincre le frottement du reducteur)
} R;

// ======================= MODES =======================
struct Mode { const char* nom; float vmax, tau, rmax, inclMax, pwmMax; };
// vmax m/s, tau = douceur des accelerations (s), rmax deg/s, inclinaison max (deg), PWM max
Mode MODES[3] = {
  {"Normal",  0.45f, 0.35f, 150.0f, 7.0f, 230.0f},
  {"Douceur", 0.15f, 1.10f,  35.0f, 2.5f, 230.0f},   // verre d'eau
  {"Sport",   0.90f, 0.20f, 300.0f, 9.0f, 255.0f},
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
volatile int raisonCoupure = 0;          // 0 rien, 1 chute > 40 deg, 2 emballement, 3 MPU perdu, 4 STOP
volatile int autoPhase = -1;             // auto-calibrage des sens (-1 = inactif)
char autoMsg[110] = "";
volatile bool aSauver = false;           // demande d'enregistrement (fait dans loop)
volatile int figureDemandee = -1;
volatile int figureActive = -1;
volatile int bipsADonner = 0;
volatile int testCote = -1, testPwm = 0;      // test moteurs depuis la page (robot desarme)
volatile uint32_t dernierTest = 0;
volatile long cptG = 0, cptD = 0;             // compteurs encodeurs (pour la page)
float biaisGx = 0, biaisGy = 0, biaisGz = 0;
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
  int r = cote * 2;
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
  for (int i = 0; i < 400; i++) { if (mpuLire(a, g)) { for (int k = 0; k < 3; k++) s[k] += g[k]; n++; } delay(3); }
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
#define NB(x) (int)(sizeof(x) / sizeof(x[0]))
struct Figure { const char* nom; const Etape* e; int n; };
const Figure FIGURES[] = {
  {"Tour 360", FIG_360, NB(FIG_360)}, {"Aller-retour", FIG_ALLERRET, NB(FIG_ALLERRET)}, {"Carre", FIG_CARRE, NB(FIG_CARRE)},
  {"Danse", FIG_DANSE, NB(FIG_DANSE)}, {"Slalom", FIG_SLALOM, NB(FIG_SLALOM)}, {"Cercle", FIG_CERCLE, NB(FIG_CERCLE)},
  {"Huit", FIG_HUIT, NB(FIG_HUIT)}, {"Toupie", FIG_TOUPIE, NB(FIG_TOUPIE)}, {"Salut", FIG_SALUT, NB(FIG_SALUT)},
  {"Zigzag", FIG_ZIGZAG, NB(FIG_ZIGZAG)}, {"Patrouille", FIG_PATROUILLE, NB(FIG_PATROUILLE)}, {"Demo", FIG_DEMO, NB(FIG_DEMO)},
};
const int NB_FIG = NB(FIGURES);

// ======================= BOUCLE DE CONTROLE (tache a 200 Hz) =======================
// conduite 0 = EQUILIBRE (robot au sol) ; conduite 1 = ROUES (robot sur support : le joystick pilote les roues directement)
const float FF_PWM = 220.0f;   // PWM par m/s (pleine puissance en 2S ~ 1,15 m/s)
const float KP_ROUE = 120.0f;  // correction de vitesse de roue en mode ROUES

void tacheControle(void*) {
  TickType_t prochain = xTaskGetTickCount();
  float a[3], g[3];
  const int NV = 8; long histG[NV] = {0}, histD[NV] = {0}; int iv = 0;   // vitesse mesuree sur 40 ms
  float vG = 0, vD = 0;
  float integ = 0, xCible = 0, capCible = 0;
  float v1 = 0, vRef = 0, r1 = 0, rRef = 0;   // filtres de douceur
  float tStable = 0, satT = 0, tDepuisArme = 0;
  int fIdx = -1, fEtape = 0; float fDepart = 0, fTemps = 0; bool fInit = false;   // figure en cours

  for (;;) {
    vTaskDelayUntil(&prochain, pdMS_TO_TICKS(5));
    if (otaEnCours) { moteursStop(); etat = DESARME; continue; }
    const Mode& M = MODES[modeActif];

    // ---------- capteurs ----------
    bool lu = mpuOK && mpuLire(a, g);
    erreursMPU = lu ? 0 : min(erreursMPU + 1, 1000);
    if (lu) {
      float accAngle = atan2f(-a[0], a[2]) * 57.29578f * SENS_ANGLE;
      float gp = (g[1] - biaisGy) * SENS_ANGLE;
      gyroP = gp;
      gyroL = (g[2] - biaisGz) * SENS_LACET;
      angle = 0.985f * (angle + gp * DT) + 0.015f * accAngle;
    }
    long cG, cD;
    portENTER_CRITICAL(&muxEnc); cG = encG; cD = encD; portEXIT_CRITICAL(&muxEnc);
    cG *= SENS_ENC_G; cD *= SENS_ENC_D;
    cptG = cG; cptD = cD;
    float nvG = (cG - histG[iv]) * M_PAR_IMP / (NV * DT), nvD = (cD - histD[iv]) * M_PAR_IMP / (NV * DT);
    histG[iv] = cG; histD[iv] = cD; iv = (iv + 1) % NV;
    vG += 0.3f * (nvG - vG); vD += 0.3f * (nvD - vD);
    vitesse = (vG + vD) * 0.5f;
    position += vitesse * DT;
    cap += gyroL * DT;
    float err = angle - R.zero;
    bool direct = (conduite == 1);

    // ---------- demandes de la page ----------
    if (demandeStop) {
      demandeStop = false; figureActive = -1; fIdx = -1; figureDemandee = -1; joyV = joyR = 0;
      etat = DESARME; verrou = true; armRestant = 0; tStable = 0; moteursStop(); raisonCoupure = 4;
      if (autoPhase >= 0) { autoPhase = -1; strcpy(autoMsg, "Auto-calibrage annule."); }
    }
    if (demandeZero) { demandeZero = false; if (etat != ARME) { R.zero = angle; verrou = true; tStable = 0; } }   // pas d'armement juste apres
    if (demandeArmer) { demandeArmer = false; verrou = false; }
    if (direct && etat != DESARME) { etat = DESARME; armRestant = 0; moteursStop(); }   // mode ROUES : jamais arme

    // ---------- securites (robot arme) ----------
    if (etat == ARME && erreursMPU > 10) { etat = DESARME; verrou = true; moteursStop(); bipsADonner = 5; fIdx = -1; figureActive = -1; raisonCoupure = 3; }
    if (etat == ARME && fabsf(err) > ANGLE_COUPURE) {
      etat = TOMBE; moteursStop(); fIdx = -1; figureActive = -1; bipsADonner = 2; raisonCoupure = 1;
      if (autoReglage) { R.kp = constrain(R.kp * 1.10f, 40.0f, 260.0f); R.kd = constrain(R.kd * 1.05f, 0.8f, 12.0f); strcpy(reglMsg, "Chute : je renforce le redressement."); }
    }

    // ---------- auto-calibrage des sens (robot au sol, desarme, retenu par une ficelle) ----------
    if (autoPhase >= 0) {
      static float tA = 0, yawAcc = 0, pitchAcc = 0, yawL = 0, yawR = 0;
      static long e0G = 0, e0D = 0, dG = 0, dD = 0;
      const float PA = 100;   // ~40 % de puissance, tres court
      if (etat == ARME || direct) { autoPhase = -1; }
      else switch (autoPhase) {
        case 0: tA = 0; yawAcc = 0; e0G = cG; autoPhase = 1; strcpy(autoMsg, "Roue gauche..."); break;
        case 1: moteur(0, PA); moteur(1, 0); yawAcc += gyroL * DT; tA += DT; if (tA > 0.35f) { moteursStop(); tA = 0; autoPhase = 2; } break;
        case 2: yawAcc += gyroL * DT; tA += DT;
                if (tA > 0.6f) { yawL = yawAcc; dG = cG - e0G; yawAcc = 0; tA = 0; e0D = cD; autoPhase = 3; strcpy(autoMsg, "Roue droite..."); } break;
        case 3: moteur(1, PA); moteur(0, 0); yawAcc += gyroL * DT; tA += DT; if (tA > 0.35f) { moteursStop(); tA = 0; autoPhase = 4; } break;
        case 4: yawAcc += gyroL * DT; tA += DT;
                if (tA > 0.6f) {
                  yawR = yawAcc; dD = cD - e0D;
                  if (labs(dG) < 15 || labs(dD) < 15) { autoPhase = -1; strcpy(autoMsg, "ECHEC : un encodeur ne compte pas (fils bleu/blanc ?). Rien n'a ete change."); break; }
                  if (fabsf(yawL) < 2 || fabsf(yawR) < 2) { autoPhase = -1; strcpy(autoMsg, "ECHEC : le robot n'a pas tourne. Les roues doivent toucher le sol. Rien n'a ete change."); break; }
                  // les deux roues "en avant" doivent faire tourner le robot dans des sens opposes
                  if ((yawL > 0) == (yawR > 0)) { SENS_MOT_D = -SENS_MOT_D; yawR = -yawR; dD = -dD; }
                  if (dG < 0) SENS_ENC_G = -SENS_ENC_G;
                  if (dD < 0) SENS_ENC_D = -SENS_ENC_D;
                  if (yawR < 0) SENS_LACET = -SENS_LACET;     // roue droite en avant = tourne a gauche = rotation positive
                  tA = 0; pitchAcc = 0; autoPhase = 5; strcpy(autoMsg, "Les deux roues...");
                } break;
        case 5: moteur(0, PA); moteur(1, PA); pitchAcc += gyroP * DT; tA += DT; if (tA > 0.25f) { moteursStop(); tA = 0; autoPhase = 6; } break;
        case 6: tA += DT;   // on ne mesure que pendant la poussee (le freinage fausserait la mesure)
                if (tA > 0.25f) {
                  // quand la base accelere vers l'avant, le corps bascule vers l'arriere : l'angle doit DIMINUER
                  if (fabsf(pitchAcc) < 0.5f) strcpy(autoMsg, "Moteurs, encodeurs et rotation regles. Angle : pas assez de mouvement, verifie-le a la main. Puis Enregistrer.");
                  else {
                    if (pitchAcc > 0) { SENS_ANGLE = -SENS_ANGLE; angle = -angle; R.zero = -R.zero; }
                    strcpy(autoMsg, "OK ! Tous les sens sont regles et enregistres. Calibre le zero puis ARMER.");
                  }
                  aSauver = true; autoPhase = -1;
                } break;
      }
      if (autoPhase >= 0) continue;
      moteursStop();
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
          if (!fInit) { fInit = true; fDepart = (E.type == 'A') ? position : ((E.type == 'T' || E.type == 'C') ? capCible : 0); fTemps = 0; }
          fTemps += DT;
          float vFig = min(M.vmax, 0.35f), rFig = min(M.rmax, 120.0f);
          bool fini = false;
          if (E.type == 'A') {
            float fait = (position - fDepart) * (E.valeur >= 0 ? 1 : -1);
            float reste = fabsf(E.valeur) - fait;
            vVoulu = (E.valeur >= 0 ? 1 : -1) * constrain(reste * 1.2f, 0.0f, vFig);
            fini = reste < 0.02f && fabsf(vitesse) < 0.05f;
          } else if (E.type == 'T') {
            float sg = (E.valeur >= 0 ? 1 : -1);
            float predit = capCible + rRef * 2.0f * M.tau;              // anticipe le retard du filtre de douceur
            float reste = fabsf(E.valeur) - (predit - fDepart) * sg;
            rVoulu = sg * constrain(reste * 2.0f, 0.0f, rFig);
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
    float k = DT / M.tau;
    v1 += (vVoulu - v1) * k; vRef += (v1 - vRef) * k;
    r1 += (rVoulu - r1) * k; rRef += (r1 - rRef) * k;
    xCible += vRef * DT;
    capCible += rRef * DT;

    // ---------- robot DESARME (mode EQUILIBRE) : test moteurs + armement ----------
    if (!actif) {
      if (testCote >= 0 && millis() - dernierTest < 300) {
        moteur(testCote, (float)testPwm); moteur(1 - testCote, 0);
        if (testCote == 0) { pwmG = testPwm; pwmD = 0; } else { pwmD = testPwm; pwmG = 0; }
      } else { testCote = -1; moteursStop(); }
      // armement AUTOMATIQUE "au vol" : robot releve (a moins de 6 deg) pendant 0,5 s, puis il prend la main
      // a l'instant ou il passe par la verticale (a moins de 1,5 deg). Pas besoin de toucher le telephone.
      if (fabsf(err) > 30) verrou = false;            // robot couche : il pourra s'armer quand on le relevera
      if (!verrou && mpuOK && erreursMPU == 0 && fabsf(err) < ANGLE_ARMEMENT && fabsf(gyroP) < 40) tStable += DT; else tStable = 0;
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
    if (doux < 1.0f) { position = 0; xCible = 0; integ = 0; }
    float angleCible = -(R.kv * doux * (vitesse - vRef) + R.kx * (position - xCible));
    angleCible = constrain(angleCible, -M.inclMax, M.inclMax);
    float e = err - angleCible;
    integ = constrain(integ + e * DT, -2.0f, 2.0f);
    float u = R.kp * e + R.kd * gyroP + R.ki * integ;
    float uT = R.kc * (capCible - cap) + R.kcd * (rRef - gyroL);
    uT = constrain(uT, -80.0f, 80.0f);
    float g2 = u - uT, d2 = u + uT;   // tourner a gauche : roue droite plus vite
    if (fabsf(g2) > 1) g2 += (g2 > 0 ? R.mort : -R.mort);
    if (fabsf(d2) > 1) d2 += (d2 > 0 ? R.mort : -R.mort);
    float lim = M.pwmMax * (0.3f + 0.7f * doux);
    g2 = constrain(g2, -lim, lim); d2 = constrain(d2, -lim, lim);

    // ---------- AUTO-REGLAGE : le robot observe son comportement toutes les 2 s et corrige ses reglages ----------
    if (autoReglage) {
      static float tW = 0, maxE = 0, sumV = 0; static int crG = 0, crE = 0, sG = 0, sE = 0, stables = 0;
      tW += DT; maxE = max(maxE, fabsf(e)); sumV += fabsf(vitesse) * DT;
      int nG = gyroP > 15 ? 1 : (gyroP < -15 ? -1 : 0); if (nG && nG != sG) { crG++; sG = nG; }
      int nE = e > 1.0f ? 1 : (e < -1.0f ? -1 : 0);      if (nE && nE != sE) { crE++; sE = nE; }
      if (tW >= 2.0f) {
        float derive = fabsf(position - xCible);
        if (crG >= 14) { R.kp *= 0.92f; R.kd *= 0.85f; strcpy(reglMsg, "Tremblement : je baisse la force et l'amortissement."); stables = 0; }
        else if (maxE > 3.0f && crE >= 3) { R.kd *= 1.12f; strcpy(reglMsg, "Balancement : j'augmente l'amortissement."); stables = 0; }
        else if (maxE > 3.0f) { R.kp *= 1.08f; strcpy(reglMsg, "Trop mou : j'augmente la force de redressement."); stables = 0; }
        else if (sumV / tW > 0.12f || derive > 0.4f) {
          R.kv = R.kv < 1 ? 3.0f : R.kv * 1.15f; R.kx = R.kx < 1 ? 2.0f : R.kx * 1.15f;
          strcpy(reglMsg, "Il part en roulant : je renforce le maintien sur place."); stables = 0;
        } else {
          stables++;
          if (stables == 3) { aSauver = true; strcpy(reglMsg, "Stable ! Reglages enregistres automatiquement."); }
          else if (stables < 3) strcpy(reglMsg, "Stable, j'observe encore...");
        }
        R.kp = constrain(R.kp, 40.0f, 260.0f); R.kd = constrain(R.kd, 0.8f, 12.0f);
        R.kv = constrain(R.kv, 0.0f, 22.0f);   R.kx = constrain(R.kx, 0.0f, 12.0f);
        tW = 0; maxE = 0; sumV = 0; crG = 0; crE = 0;
      }
    }

    // securite emballement (ex. roues en l'air) : pleine puissance > 1 s ou vitesse folle -> coupure
    if (doux >= 1.0f && fabsf(u) >= M.pwmMax * 0.97f) satT += DT; else satT = 0;
    if (satT > 1.5f || fabsf(vitesse) > M.vmax + 1.0f) {
      etat = DESARME; verrou = true; moteursStop(); bipsADonner = 4; satT = 0; fIdx = -1; figureActive = -1; raisonCoupure = 2;
      continue;
    }
    moteur(0, g2); moteur(1, d2);
    pwmG = g2; pwmD = d2;
  }
}

// ======================= PAGE WEB =======================
#include "page.h"   // la page web est dans page.h

void envoyerJSON(const String& s) { serveur.send(200, "application/json", s); }
float argF(const char* n, float def) { return serveur.hasArg(n) ? serveur.arg(n).toFloat() : def; }
void envoyerTelemetrie() {
  char b[640];
  snprintf(b, sizeof(b), "{\"a\":%.2f,\"v\":%.3f,\"x\":%.3f,\"pg\":%.0f,\"pd\":%.0f,\"e\":%d,\"m\":%d,\"f\":%d,\"k\":%d,\"o\":%d,\"cg\":%ld,\"cd\":%ld,\"c\":%.1f,\"d\":%d,\"w\":%.1f,\"rc\":%d,\"au\":%d,\"am\":\"%s\",\"ar\":%d,\"rm\":\"%s\"}",
           (float)(angle - R.zero), (float)vitesse, (float)position, (float)pwmG, (float)pwmD, (int)etat, (int)modeActif,
           (int)figureActive, (int)verrou, (int)(mpuOK && erreursMPU == 0), (long)cptG, (long)cptD, (float)cap, (int)conduite, (float)armRestant, (int)raisonCoupure, (int)autoPhase, autoMsg, (int)autoReglage, reglMsg);
  envoyerJSON(b);
}
void envoyerCfg() {
  char b[360];
  snprintf(b, sizeof(b), "{\"kp\":%.1f,\"kd\":%.2f,\"ki\":%.1f,\"kv\":%.2f,\"kx\":%.2f,\"kc\":%.2f,\"kcd\":%.2f,\"mort\":%.0f,"
           "\"angle\":%d,\"mg\":%d,\"md\":%d,\"eg\":%d,\"ed\":%d,\"lacet\":%d,\"ar\":%d}",
           R.kp, R.kd, R.ki, R.kv, R.kx, R.kc, R.kcd, R.mort, (int)SENS_ANGLE, (int)SENS_MOT_G, (int)SENS_MOT_D, (int)SENS_ENC_G, (int)SENS_ENC_D, (int)SENS_LACET, (int)autoReglage);
  envoyerJSON(b);
}

void sauver() {
  prefs.putFloat("kp", R.kp); prefs.putFloat("kd", R.kd); prefs.putFloat("ki", R.ki); prefs.putFloat("kv", R.kv);
  prefs.putFloat("kx", R.kx); prefs.putFloat("kc", R.kc); prefs.putFloat("kcd", R.kcd); prefs.putFloat("zero", R.zero);
  prefs.putFloat("mort", R.mort); prefs.putInt("mode", modeActif);
  prefs.putInt("sA", SENS_ANGLE); prefs.putInt("sMG", SENS_MOT_G); prefs.putInt("sMD", SENS_MOT_D);
  prefs.putInt("sEG", SENS_ENC_G); prefs.putInt("sED", SENS_ENC_D); prefs.putInt("sL", SENS_LACET);
}
void charger() {
  R.kp = prefs.getFloat("kp", R.kp); R.kd = prefs.getFloat("kd", R.kd); R.ki = prefs.getFloat("ki", R.ki);
  R.kv = prefs.getFloat("kv", R.kv); R.kx = prefs.getFloat("kx", R.kx); R.kc = prefs.getFloat("kc", R.kc);
  R.kcd = prefs.getFloat("kcd", R.kcd); R.zero = prefs.getFloat("zero", R.zero); R.mort = prefs.getFloat("mort", R.mort);
  modeActif = constrain(prefs.getInt("mode", 0), 0, 2);
  SENS_ANGLE = prefs.getInt("sA", 1) < 0 ? -1 : 1; SENS_MOT_G = prefs.getInt("sMG", 1) < 0 ? -1 : 1;
  SENS_MOT_D = prefs.getInt("sMD", 1) < 0 ? -1 : 1; SENS_ENC_G = prefs.getInt("sEG", 1) < 0 ? -1 : 1;
  SENS_ENC_D = prefs.getInt("sED", 1) < 0 ? -1 : 1; SENS_LACET = prefs.getInt("sL", 1) < 0 ? -1 : 1;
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
    }
    envoyerCfg();
  });
  serveur.on("/m", []() { modeActif = constrain((int)argF("n", 0), 0, 2); serveur.send(200, "text/plain", "ok"); });
  serveur.on("/f", []() { int n = (int)argF("n", -1); if (n >= 0 && n < NB_FIG && (etat == ARME || conduite == 1)) figureDemandee = n; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/arm", []() { demandeArmer = true; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/auto", []() { if (etat != ARME && conduite == 0 && autoPhase < 0) { strcpy(autoMsg, "Demarrage..."); autoPhase = 0; } serveur.send(200, "text/plain", "ok"); });
  serveur.on("/sym", []() {   // boutons "symptomes" : 0 tremble, 1 se balance, 2 tombe mollement, 3 part en roulant, 4 trop brutal
    int n = (int)argF("n", -1);
    if (n == 0) { R.kp *= 0.90f; R.kd *= 0.85f; }
    else if (n == 1) { R.kd *= 1.15f; }
    else if (n == 2) { R.kp *= 1.12f; R.kd *= 1.05f; }
    else if (n == 3) { R.kv = R.kv < 1 ? 3.0f : R.kv * 1.25f; R.kx = R.kx < 1 ? 2.0f : R.kx * 1.25f; }
    else if (n == 4) { R.kv *= 0.8f; R.kx *= 0.8f; }
    R.kp = constrain(R.kp, 40.0f, 260.0f); R.kd = constrain(R.kd, 0.8f, 12.0f);
    R.kv = constrain(R.kv, 0.0f, 22.0f);   R.kx = constrain(R.kx, 0.0f, 12.0f);
    envoyerCfg();
  });
  serveur.on("/autoreg", []() { autoReglage = argF("on", 0) > 0.5f; strcpy(reglMsg, autoReglage ? "Auto-reglage actif : fais-le rouler doucement." : ""); envoyerCfg(); });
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
    if ((int)argF("n", 0) == 1) { R.kp = 90; R.kd = 3.0f; R.ki = 0; R.kv = 0; R.kx = 0; R.mort = 15; }
    else { Reglages d; R.kp = d.kp; R.kd = d.kd; R.ki = d.ki; R.kv = d.kv; R.kx = d.kx; R.kc = d.kc; R.kcd = d.kcd; R.mort = d.mort; }
    envoyerCfg();
  });
  serveur.on("/cond", []() { int n = constrain((int)argF("n", 0), 0, 1); if (n != conduite) { demandeStop = true; conduite = n; } serveur.send(200, "text/plain", "ok"); });
  serveur.on("/s", []() { demandeStop = true; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/zero", []() { demandeZero = true; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/save", []() { sauver(); bipsADonner = 1; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/p", []() {
    R.kp = argF("kp", R.kp); R.kd = argF("kd", R.kd); R.ki = argF("ki", R.ki); R.kv = argF("kv", R.kv);
    R.kx = argF("kx", R.kx); R.kc = argF("kc", R.kc); R.kcd = argF("kcd", R.kcd); R.mort = argF("mort", R.mort);
    serveur.send(200, "text/plain", "ok");
  });
  serveur.on("/cfg", []() { envoyerCfg(); });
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
    float a[3], g[3]; if (mpuLire(a, g)) angle = atan2f(-a[0], a[2]) * 57.29578f * SENS_ANGLE;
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
