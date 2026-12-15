/*
  ROBOT AUTO-EQUILIBRE — code complet
  ESP32 DevKit · 2 x BTS7960 · MPU-6050 · 2 encodeurs REV · moteurs REV HD Hex (5:1 + 3:1) · batterie 2S

  - Equilibre : 3 boucles (angle, vitesse, position) + boucle de cap (rotation) au gyroscope
  - Pilotage par page web : connecte ton telephone au Wi-Fi "Robot-Equilibre" (mot de passe 12345678)
    puis ouvre http://192.168.4.1
  - Modes : Normal, Douceur (verre d'eau), Sport
  - Figures : tour 360°, aller-retour, carre, danse, slalom
  - Reglages PID modifiables depuis la page et enregistres dans la memoire (restent apres extinction)
  - Securites : armement quand le robot est droit, coupure au-dela de 40°, arret si la page ne repond plus

  AUCUNE bibliotheque a installer : tout vient avec la carte ESP32 dans l'IDE Arduino.

  AVANT LE PREMIER ESSAI : regle les 5 constantes "SENS_..." avec la procedure du PDF.
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>

// ======================= BROCHES =======================
const int G_RPWM = 27, G_LPWM = 13;   // driver moteur GAUCHE
const int D_RPWM = 15, D_LPWM = 17;   // driver moteur DROIT
const int PIN_SDA = 21, PIN_SCL = 22; // MPU-6050
const int ENC_G_A = 32, ENC_G_B = 33; // encodeur gauche
const int ENC_D_A = 25, ENC_D_B = 26; // encodeur droit
const int PIN_BUZZ = 2;

// ======================= SENS (a regler une fois, voir le PDF) =======================
const int SENS_ANGLE = 1;   // l'angle doit etre POSITIF quand le robot penche en AVANT
const int SENS_MOT_G = 1;   // PWM positif = roue gauche vers l'AVANT
const int SENS_MOT_D = 1;   // PWM positif = roue droite vers l'AVANT
const int SENS_ENC_G = 1;   // le compteur gauche doit MONTER quand la roue va en AVANT
const int SENS_ENC_D = 1;   // le compteur droit doit MONTER quand la roue va en AVANT
const int SENS_LACET = 1;   // tourner a GAUCHE doit donner une vitesse de rotation POSITIVE

// ======================= ROBOT =======================
const float IMP_TOUR   = 423.0;          // impulsions par tour de roue (5:1 + 3:1)
const float ROUE_M     = 0.090;          // diametre roue (m)
const float M_PAR_IMP  = 3.14159265f * ROUE_M / IMP_TOUR;
const float VOIE_M     = 0.30;           // distance entre les 2 roues (m) environ
const float DT         = 0.005f;         // boucle a 200 Hz
const int   PWM_FREQ   = 20000, PWM_BITS = 8;
const float ANGLE_COUPURE = 40.0f;       // degres
const float ANGLE_ARMEMENT = 4.0f;       // degres : le robot s'arme quand il est presque droit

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
  float mort = 8.0f;   // zone morte moteur (PWM ajoute pour vaincre le frottement)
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
volatile bool verrou = false;            // apres STOP : il faut appuyer sur ARMER (ou coucher le robot)
volatile int figureDemandee = -1;
volatile int figureActive = -1;
volatile int bipsADonner = 0;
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
// une etape : type 'A' avancer (metres, signe = sens), 'T' tourner (degres, + = gauche), 'P' pause (s)
struct Etape { char type; float valeur; };
const Etape FIG_360[]      = {{'T', 360}, {'P', 0.5f}};
const Etape FIG_ALLERRET[] = {{'A', 1.0f}, {'P', 0.5f}, {'T', 180}, {'P', 0.3f}, {'A', 1.0f}, {'P', 0.5f}, {'T', 180}};
const Etape FIG_CARRE[]    = {{'A', 0.5f}, {'T', 90}, {'A', 0.5f}, {'T', 90}, {'A', 0.5f}, {'T', 90}, {'A', 0.5f}, {'T', 90}};
const Etape FIG_DANSE[]    = {{'T', 45}, {'T', -90}, {'T', 45}, {'A', 0.15f}, {'A', -0.15f}, {'T', 360}, {'A', 0.15f}, {'A', -0.15f}};
const Etape FIG_SLALOM[]   = {{'T', 30}, {'A', 0.4f}, {'T', -60}, {'A', 0.4f}, {'T', 60}, {'A', 0.4f}, {'T', -30}};
struct Figure { const char* nom; const Etape* e; int n; };
const Figure FIGURES[] = {
  {"Tour 360", FIG_360, 2}, {"Aller-retour", FIG_ALLERRET, 7}, {"Carre", FIG_CARRE, 8},
  {"Danse", FIG_DANSE, 8}, {"Slalom", FIG_SLALOM, 7},
};
const int NB_FIG = 5;

// ======================= BOUCLE DE CONTROLE (tache a 200 Hz) =======================
void tacheControle(void*) {
  TickType_t prochain = xTaskGetTickCount();
  float a[3], g[3];
  const int NV = 8; long histG[NV] = {0}, histD[NV] = {0}; int iv = 0;   // vitesse mesuree sur 40 ms
  float vG = 0, vD = 0;
  float integ = 0, xCible = 0, capCible = 0;
  float v1 = 0, vRef = 0, r1 = 0, rRef = 0;   // filtres de douceur
  float tStable = 0;
  // figure en cours
  int fIdx = -1, fEtape = 0; float fDepart = 0, fTemps = 0; bool fInit = false;

  for (;;) {
    vTaskDelayUntil(&prochain, pdMS_TO_TICKS(5));
    const Mode& M = MODES[modeActif];

    // ---- capteurs ----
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
    float nvG = (cG - histG[iv]) * M_PAR_IMP / (NV * DT), nvD = (cD - histD[iv]) * M_PAR_IMP / (NV * DT);
    histG[iv] = cG; histD[iv] = cD; iv = (iv + 1) % NV;
    vG += 0.3f * (nvG - vG); vD += 0.3f * (nvD - vD);
    vitesse = (vG + vD) * 0.5f;
    position += vitesse * DT;
    cap += gyroL * DT;
    float err = angle - R.zero;

    // ---- demandes de la page ----
    if (demandeStop) { demandeStop = false; figureActive = -1; fIdx = -1; joyV = joyR = 0;
                       etat = DESARME; verrou = true; moteursStop(); }
    if (demandeZero) { demandeZero = false; if (etat != ARME) { R.zero = angle; } }

    // ---- machine d'etat : armement / chute ----
    if (etat == ARME && erreursMPU > 10) { etat = DESARME; verrou = true; moteursStop(); bipsADonner = 5; }   // capteur perdu
    if (etat == ARME && fabsf(err) > ANGLE_COUPURE) { etat = TOMBE; moteursStop(); figureActive = -1; fIdx = -1; bipsADonner = 2; }
    if (etat != ARME) {
      moteursStop();
      if (fabsf(err) > 30) verrou = false;   // robot couche puis releve : on peut re-armer
      if (mpuOK && erreursMPU == 0 && !verrou && fabsf(err) < ANGLE_ARMEMENT && fabsf(gyroP) < 20) tStable += DT; else tStable = 0;
      etat = (tStable > 0) ? ARMEMENT : (etat == TOMBE ? TOMBE : DESARME);
      if (tStable > 0.8f) {   // robot tenu droit 0,8 s -> on arme
        etat = ARME; tStable = 0; integ = 0; position = 0; xCible = 0; cap = 0; capCible = 0;
        v1 = vRef = r1 = rRef = 0; vG = vD = 0; bipsADonner = 3;
      }
      continue;
    }

    // ---- consignes : joystick ou figure ----
    float vVoulu = 0, rVoulu = 0;
    if (figureDemandee >= 0) { fIdx = figureDemandee; figureDemandee = -1; fEtape = 0; fInit = false; figureActive = fIdx; }
    if (fIdx >= 0) {
      const Figure& F = FIGURES[fIdx];
      if (fEtape >= F.n) { fIdx = -1; figureActive = -1; }
      else {
        const Etape& E = F.e[fEtape];
        if (!fInit) { fInit = true; fDepart = (E.type == 'A') ? position : (E.type == 'T' ? capCible : 0); fTemps = 0; }
        fTemps += DT;
        float vFig = min(M.vmax, 0.35f), rFig = min(M.rmax, 120.0f);
        bool fini = false;
        if (E.type == 'A') {
          float fait = (position - fDepart) * (E.valeur >= 0 ? 1 : -1);
          float reste = fabsf(E.valeur) - fait;
          vVoulu = (E.valeur >= 0 ? 1 : -1) * constrain(reste * 1.2f, 0.0f, vFig);
          fini = reste < 0.02f && fabsf(vitesse) < 0.05f;
        } else if (E.type == 'T') {
          float fait = (capCible - fDepart) * (E.valeur >= 0 ? 1 : -1);
          float reste = fabsf(E.valeur) - fait;
          rVoulu = (E.valeur >= 0 ? 1 : -1) * constrain(reste * 2.0f, 0.0f, rFig);
          fini = reste < 1.0f && fabsf(gyroL) < 15;
        } else { fini = fTemps >= E.valeur; }
        if (fini || fTemps > 15) { fEtape++; fInit = false; }
      }
    } else {
      if (millis() - dernierJoy > 600) { joyV = 0; joyR = 0; }   // la page ne repond plus -> on s'arrete
      vVoulu = joyV * M.vmax;
      rVoulu = joyR * M.rmax;
    }

    // ---- douceur : filtre du 2e ordre (pas d'a-coups) ----
    float k = DT / M.tau;
    v1 += (vVoulu - v1) * k; vRef += (v1 - vRef) * k;
    r1 += (rVoulu - r1) * k; rRef += (r1 - rRef) * k;
    xCible += vRef * DT;
    capCible += rRef * DT;

    // ---- boucles vitesse + position -> angle cible ----
    float angleCible = -(R.kv * (vitesse - vRef) + R.kx * (position - xCible));
    angleCible = constrain(angleCible, -M.inclMax, M.inclMax);

    // ---- boucle d'angle ----
    float e = err - angleCible;
    integ = constrain(integ + e * DT, -2.0f, 2.0f);
    float u = R.kp * e + R.kd * gyroP + R.ki * integ;

    // ---- boucle de cap (rotation) ----
    float uT = R.kc * (capCible - cap) + R.kcd * (rRef - gyroL);
    uT = constrain(uT, -80.0f, 80.0f);

    float g2 = u - uT, d2 = u + uT;   // tourner a gauche : roue droite plus vite
    if (fabsf(g2) > 1) g2 += (g2 > 0 ? R.mort : -R.mort);
    if (fabsf(d2) > 1) d2 += (d2 > 0 ? R.mort : -R.mort);
    g2 = constrain(g2, -M.pwmMax, M.pwmMax); d2 = constrain(d2, -M.pwmMax, M.pwmMax);
    moteur(0, g2); moteur(1, d2);
    pwmG = g2; pwmD = d2;
  }
}

// ======================= PAGE WEB =======================
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="fr"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no"><title>Robot</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#14171c;color:#eef0f3;font:16px system-ui,sans-serif;padding:10px;max-width:520px;margin:auto}
h1{font-size:22px;margin:4px 0}.st{display:flex;gap:6px;flex-wrap:wrap;margin:6px 0}.st div{background:#1f242b;border-radius:10px;padding:6px 10px;flex:1;min-width:70px}
.st b{display:block;font-size:20px}.st span{font-size:12px;color:#9aa3af}
#etat{padding:6px 12px;border-radius:999px;font-weight:700;display:inline-block;background:#555}
#joy{width:240px;height:240px;border-radius:50%;background:#1f242b;border:3px solid #313843;margin:12px auto;position:relative;touch-action:none}
#bal{width:80px;height:80px;border-radius:50%;background:#f2c218;position:absolute;left:80px;top:80px}
.g{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin:6px 0}
button{min-height:46px;border:0;border-radius:10px;background:#2a313a;color:#eef0f3;font-weight:700;font-size:15px}
button.on{background:#f2c218;color:#111}#stop{background:#d63a3a;min-height:58px;font-size:20px}#arm{background:#2f9e5b;min-height:58px}
canvas{width:100%;height:90px;background:#1f242b;border-radius:10px}
details{background:#1f242b;border-radius:10px;padding:8px;margin:8px 0}summary{font-weight:700}
label{display:block;margin:8px 0 0;font-size:14px}input[type=range]{width:100%;height:30px}
.h{font-size:13px;color:#9aa3af}
</style></head><body>
<h1>Robot auto-équilibré <span id="etat">...</span></h1>
<div class="st"><div><b id="a">0</b><span>angle °</span></div><div><b id="v">0</b><span>vitesse m/s</span></div><div><b id="p">0</b><span>PWM</span></div><div><b id="x">0</b><span>position m</span></div></div>
<canvas id="c"></canvas>
<div class="g" style="grid-template-columns:2fr 1fr"><button id="stop">STOP</button><button id="arm">ARMER</button></div>
<div id="joy"><div id="bal"></div></div>
<div class="h">Mode</div><div class="g" id="modes"></div>
<div class="h">Figures</div><div class="g" id="figs"></div>
<details><summary>Réglages PID</summary><div id="pid"></div>
<div class="g"><button id="save">Enregistrer</button><button id="zero">Calibrer le zéro</button><button id="reload">Recharger</button></div>
<div class="h">« Calibrer le zéro » : robot désarmé, tiens-le bien droit à son point d'équilibre, puis appuie.</div></details>
<script>
{
const $=i=>document.getElementById(i),q=u=>fetch(u).catch(()=>{});
const MODES=["Normal","Douceur (verre d'eau)","Sport"],FIGS=["Tour 360°","Aller-retour","Carré","Danse","Slalom"];
const P=[["kp","Kp angle",0,300,1],["kd","Kd angle",0,15,0.1],["ki","Ki angle",0,200,1],["kv","Kv vitesse",0,30,0.1],["kx","Kx position",0,20,0.1],["kc","Kc cap",0,10,0.1],["kcd","Kcd cap",0,3,0.05],["mort","Zone morte",0,40,1]];
$("modes").innerHTML=MODES.map((m,i)=>`<button data-m="${i}">${m}</button>`).join("");
$("figs").innerHTML=FIGS.map((m,i)=>`<button data-f="${i}">${m}</button>`).join("");
$("pid").innerHTML=P.map(p=>`<label>${p[1]} : <b id="o_${p[0]}"></b><input type="range" id="r_${p[0]}" min="${p[2]}" max="${p[3]}" step="${p[4]}"></label>`).join("");
document.querySelectorAll("[data-m]").forEach(b=>b.onclick=()=>q("/m?n="+b.dataset.m));
document.querySelectorAll("[data-f]").forEach(b=>b.onclick=()=>q("/f?n="+b.dataset.f));
$("stop").onclick=()=>q("/s");$("arm").onclick=()=>q("/arm");$("save").onclick=()=>q("/save");$("zero").onclick=()=>q("/zero");
function cfg(){fetch("/cfg").then(r=>r.json()).then(c=>P.forEach(p=>{$("r_"+p[0]).value=c[p[0]];$("o_"+p[0]).textContent=c[p[0]];}));}
$("reload").onclick=cfg;cfg();
P.forEach(p=>$("r_"+p[0]).addEventListener("change",e=>{$("o_"+p[0]).textContent=e.target.value;q(`/p?${p[0]}=${e.target.value}`);}));
P.forEach(p=>$("r_"+p[0]).addEventListener("input",e=>{$("o_"+p[0]).textContent=e.target.value;}));
// joystick
let jv=0,jr=0,act=false;const J=$("joy"),B=$("bal");
function mv(e){const r=J.getBoundingClientRect();let dx=(e.clientX-r.left-r.width/2)/(r.width/2-40),dy=(e.clientY-r.top-r.height/2)/(r.height/2-40);
 const n=Math.hypot(dx,dy);if(n>1){dx/=n;dy/=n;}jv=-dy;jr=-dx;B.style.left=(80+dx*80)+"px";B.style.top=(80+dy*80)+"px";}
J.addEventListener("pointerdown",e=>{act=true;J.setPointerCapture(e.pointerId);mv(e);});
J.addEventListener("pointermove",e=>{if(act)mv(e);});
const fin=()=>{act=false;jv=jr=0;B.style.left="80px";B.style.top="80px";};
J.addEventListener("pointerup",fin);J.addEventListener("pointercancel",fin);
setInterval(()=>q(`/j?v=${jv.toFixed(2)}&r=${jr.toFixed(2)}`),150);
// telemetrie
const C=$("c"),X=C.getContext("2d"),H=[];
const ET=["Désarmé — tiens-le droit","Armement...","Armé","Tombé — relève-le"],ETV="Stoppé — appuie sur ARMER",COL=["#555","#c99d00","#2f9e5b","#d63a3a"];
setInterval(()=>fetch("/t").then(r=>r.json()).then(t=>{
 $("a").textContent=t.a.toFixed(1);$("v").textContent=t.v.toFixed(2);$("p").textContent=Math.round(t.p);$("x").textContent=t.x.toFixed(2);
 $("etat").textContent=(t.k&&t.e!==2?ETV:ET[t.e])+(t.f>=0?" · "+FIGS[t.f]:"");$("etat").style.background=COL[t.e];
 document.querySelectorAll("[data-m]").forEach(b=>b.classList.toggle("on",+b.dataset.m===t.m));
 H.push(t.a);if(H.length>120)H.shift();
 C.width=C.clientWidth;C.height=C.clientHeight;X.strokeStyle="#313843";X.beginPath();X.moveTo(0,C.height/2);X.lineTo(C.width,C.height/2);X.stroke();
 X.strokeStyle="#f2c218";X.lineWidth=2;X.beginPath();H.forEach((a,i)=>{const px=i*C.width/119,py=C.height/2-a*C.height/30;i?X.lineTo(px,py):X.moveTo(px,py);});X.stroke();
}).catch(()=>{$("etat").textContent="Pas de connexion";$("etat").style.background="#555";}),200);
}
</script></body></html>)HTML";

void envoyerJSON(const String& s) { serveur.send(200, "application/json", s); }
float argF(const char* n, float def) { return serveur.hasArg(n) ? serveur.arg(n).toFloat() : def; }

void sauver() {
  prefs.putFloat("kp", R.kp); prefs.putFloat("kd", R.kd); prefs.putFloat("ki", R.ki); prefs.putFloat("kv", R.kv);
  prefs.putFloat("kx", R.kx); prefs.putFloat("kc", R.kc); prefs.putFloat("kcd", R.kcd); prefs.putFloat("zero", R.zero);
  prefs.putFloat("mort", R.mort); prefs.putInt("mode", modeActif);
}
void charger() {
  R.kp = prefs.getFloat("kp", R.kp); R.kd = prefs.getFloat("kd", R.kd); R.ki = prefs.getFloat("ki", R.ki);
  R.kv = prefs.getFloat("kv", R.kv); R.kx = prefs.getFloat("kx", R.kx); R.kc = prefs.getFloat("kc", R.kc);
  R.kcd = prefs.getFloat("kcd", R.kcd); R.zero = prefs.getFloat("zero", R.zero); R.mort = prefs.getFloat("mort", R.mort);
  modeActif = constrain(prefs.getInt("mode", 0), 0, 2);
}

void routesWeb() {
  serveur.on("/", []() { serveur.send_P(200, "text/html", PAGE); });
  serveur.on("/t", []() {
    char b[160];
    snprintf(b, sizeof(b), "{\"a\":%.2f,\"v\":%.3f,\"x\":%.3f,\"p\":%.0f,\"e\":%d,\"m\":%d,\"f\":%d,\"k\":%d}",
             (float)(angle - R.zero), (float)vitesse, (float)position, (float)((pwmG + pwmD) * 0.5f), (int)etat, (int)modeActif, (int)figureActive, (int)verrou);
    envoyerJSON(b);
  });
  serveur.on("/j", []() {
    joyV = constrain(argF("v", 0), -1.0f, 1.0f); joyR = constrain(argF("r", 0), -1.0f, 1.0f);
    dernierJoy = millis(); serveur.send(200, "text/plain", "ok");
  });
  serveur.on("/m", []() { modeActif = constrain((int)argF("n", 0), 0, 2); serveur.send(200, "text/plain", "ok"); });
  serveur.on("/f", []() { int n = (int)argF("n", -1); if (n >= 0 && n < NB_FIG && etat == ARME) figureDemandee = n; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/arm", []() { verrou = false; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/s", []() { demandeStop = true; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/zero", []() { demandeZero = true; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/save", []() { sauver(); bipsADonner = 1; serveur.send(200, "text/plain", "ok"); });
  serveur.on("/p", []() {
    R.kp = argF("kp", R.kp); R.kd = argF("kd", R.kd); R.ki = argF("ki", R.ki); R.kv = argF("kv", R.kv);
    R.kx = argF("kx", R.kx); R.kc = argF("kc", R.kc); R.kcd = argF("kcd", R.kcd); R.mort = argF("mort", R.mort);
    serveur.send(200, "text/plain", "ok");
  });
  serveur.on("/cfg", []() {
    char b[220];
    snprintf(b, sizeof(b), "{\"kp\":%.1f,\"kd\":%.2f,\"ki\":%.1f,\"kv\":%.2f,\"kx\":%.2f,\"kc\":%.2f,\"kcd\":%.2f,\"mort\":%.0f}",
             R.kp, R.kd, R.ki, R.kv, R.kx, R.kc, R.kcd, R.mort);
    envoyerJSON(b);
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
