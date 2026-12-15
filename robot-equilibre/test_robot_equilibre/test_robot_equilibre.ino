/*
  TEST DU ROBOT AUTO-EQUILIBRE (etape 1) — version 2 drivers
  Teste separement : moteurs, encodeurs, MPU-6050.
  Rien ne s'equilibre encore : on verifie juste que tout marche.

  Materiel : ESP32 DevKit, 2 BTS7960 (un par moteur), MPU-6050,
             2 encodeurs REV, buzzer sur GPIO 2. Batterie 2S.

  UTILISATION
  1. Robot sur le support d'etabli, ROUES EN L'AIR.
  2. Televerser avec l'USB (fil VIN debranche !).
  3. Moniteur serie a 115200 bauds, fin de ligne "Nouvelle ligne".
  4. Taper une lettre puis Entree :
       e = encodeurs (tourne une roue d'un tour a la main)
       i = MPU (penche le robot)
       g = moteur GAUCHE seul : la puissance monte de 0 a 70 % (avant), puis pareil en arriere  -> batterie ON obligatoire
       d = moteur DROIT seul
       m = les 2 moteurs ensemble
       z = remettre les compteurs a zero
       s = STOP (arrete tout)
*/

#include <Wire.h>

// ---------------- broches ----------------
const int G_RPWM = 27, G_LPWM = 13;   // driver GAUCHE
const int D_RPWM = 15, D_LPWM = 17;   // driver DROIT
const int PIN_SDA  = 21;   // MPU
const int PIN_SCL  = 22;
const int ENC_G_A  = 32;   // encodeur gauche
const int ENC_G_B  = 33;
const int ENC_D_A  = 25;   // encodeur droit
const int ENC_D_B  = 26;
const int PIN_BUZZ = 2;

// ---------------- reglages ----------------
const int   PWM_FREQ   = 20000;  // 20 kHz : moteurs silencieux
const int   PWM_BITS   = 8;      // 0..255
const int   PWM_MAX    = 180;    // LIMITE pour les tests (sur 255) ~70 %
const float IMP_TOUR   = 423.0;  // impulsions par tour de roue (5:1 + 3:1), a confirmer
const float ROUE_MM    = 90.0;
uint8_t MPU_ADDR = 0x68;

// ---------------- encodeurs (quadrature) ----------------
volatile long compteG = 0, compteD = 0;
volatile uint8_t etatG = 0, etatD = 0;
// table : +1 / -1 selon la transition (ancien<<2 | nouveau)
const int8_t QTAB[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR isrG() {
  uint8_t s = (digitalRead(ENC_G_A) << 1) | digitalRead(ENC_G_B);
  compteG += QTAB[(etatG << 2) | s]; etatG = s;
}
void IRAM_ATTR isrD() {
  uint8_t s = (digitalRead(ENC_D_A) << 1) | digitalRead(ENC_D_B);
  compteD += QTAB[(etatD << 2) | s]; etatD = s;
}

// ---------------- moteurs (compatible ESP32 core 2.x et 3.x) ----------------
const int PINS[4] = {G_RPWM, G_LPWM, D_RPWM, D_LPWM};
void pwmInit() {
  for (int i = 0; i < 4; i++) {
    pinMode(PINS[i], OUTPUT); digitalWrite(PINS[i], LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PINS[i], PWM_FREQ, PWM_BITS);
#else
    ledcSetup(i, PWM_FREQ, PWM_BITS); ledcAttachPin(PINS[i], i);
#endif
  }
}
void pwmWrite(int idx, int val) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PINS[idx], val);
#else
  ledcWrite(idx, val);
#endif
}
// cote 0 = gauche, 1 = droit ; v : -255..255 (positif = RPWM). Limite a PWM_MAX.
void moteur(int cote, int v) {
  v = constrain(v, -PWM_MAX, PWM_MAX); int r = cote * 2;
  if (v >= 0) { pwmWrite(r + 1, 0); pwmWrite(r, v); }
  else        { pwmWrite(r, 0); pwmWrite(r + 1, -v); }
}
void moteurs(int v) { moteur(0, v); moteur(1, v); }

// ---------------- MPU-6050 (sans bibliotheque) ----------------
bool mpuOK = false;
void mpuEcrire(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
void scanI2C() {
  Serial.print("Scan I2C : "); int n = 0;
  for (uint8_t a = 1; a < 127; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { Serial.printf("0x%02X ", a); n++; } }
  Serial.println(n ? "" : "AUCUN appareil -> verifie SDA=21, SCL=22, VCC=3V3, GND");
}
bool mpuInit() {
  const uint8_t adr[2] = {0x68, 0x69}; int i = 0;
  for (; i < 2; i++) { Wire.beginTransmission(adr[i]); if (Wire.endTransmission() == 0) break; }
  if (i == 2) return false;
  MPU_ADDR = adr[i];
  mpuEcrire(0x6B, 0x00);  // reveil
  mpuEcrire(0x1A, 0x03);  // filtre passe-bas ~44 Hz
  mpuEcrire(0x1B, 0x08);  // gyro +-500 deg/s
  mpuEcrire(0x1C, 0x08);  // accel +-4 g
  return true;
}
bool mpuLire(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) r[i] = (Wire.read() << 8) | Wire.read();
  ax = r[0] / 8192.0; ay = r[1] / 8192.0; az = r[2] / 8192.0;      // en g
  gx = r[4] / 65.5;   gy = r[5] / 65.5;   gz = r[6] / 65.5;        // en deg/s
  return true;
}

// ---------------- utilitaires ----------------
void bip(int n, int ms = 80) {
  for (int i = 0; i < n; i++) { digitalWrite(PIN_BUZZ, HIGH); delay(ms); digitalWrite(PIN_BUZZ, LOW); delay(ms); }
}
char mode = 's';
bool enCours = false;      // test moteurs en cours
uint32_t debut = 0;

void setup() {
  // moteurs a l'arret AVANT tout le reste
  pwmInit(); moteurs(0);

  pinMode(PIN_BUZZ, OUTPUT);
  Serial.begin(115200); delay(300);

  pinMode(ENC_G_A, INPUT_PULLUP); pinMode(ENC_G_B, INPUT_PULLUP);
  pinMode(ENC_D_A, INPUT_PULLUP); pinMode(ENC_D_B, INPUT_PULLUP);
  etatG = (digitalRead(ENC_G_A) << 1) | digitalRead(ENC_G_B);
  etatD = (digitalRead(ENC_D_A) << 1) | digitalRead(ENC_D_B);
  attachInterrupt(digitalPinToInterrupt(ENC_G_A), isrG, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_G_B), isrG, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_D_A), isrD, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_D_B), isrD, CHANGE);

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Serial.println();
  scanI2C();
  mpuOK = mpuInit();

  Serial.println("=== TEST ROBOT AUTO-EQUILIBRE ===");
  Serial.println(mpuOK ? "MPU-6050 : OK" : "MPU-6050 : PAS TROUVE (verifie SDA=21, SCL=22, 3V3, GND)");
  Serial.println("Lettres : e = encodeurs, i = MPU, g = moteur gauche, d = moteur droit, m = les 2, z = zero, s = STOP");
  bip(mpuOK ? 1 : 3);
}

void loop() {
  // lecture des commandes
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'e' || c == 'i' || c == 'm' || c == 'g' || c == 'd' || c == 's' || c == 'z') {
      moteurs(0); enCours = false;
      if (c == 'z') { noInterrupts(); compteG = compteD = 0; interrupts(); Serial.println("Compteurs a zero."); }
      else { mode = c; Serial.print("Mode : "); Serial.println(c); }
      if (c == 's') Serial.println("STOP.");
    }
  }

  static uint32_t t = 0;
  if (millis() - t < 100) return;   // affichage 10 fois par seconde
  t = millis();

  if (mode == 'e') {
    noInterrupts(); long g = compteG, d = compteD; interrupts();
    Serial.printf("Gauche : %6ld imp (%.2f tours)   Droit : %6ld imp (%.2f tours)\n",
                  g, g / IMP_TOUR, d, d / IMP_TOUR);
  }
  else if (mode == 'i') {
    float ax, ay, az, gx, gy, gz;
    if (mpuOK && mpuLire(ax, ay, az, gx, gy, gz)) {
      float angle = atan2(-ax, az) * 57.2958;   // meme calcul que le code complet
      Serial.printf("ANGLE %6.1f deg (doit etre + en penchant en AVANT) | gyro tangage %6.1f | rotation (lacet) %6.1f (doit etre + en tournant a GAUCHE)\n",
                    angle, gy, gz);
    } else Serial.println("MPU : pas de reponse");
  }
  else if (mode == 'm' || mode == 'g' || mode == 'd') {
    // sequence : rampe 0 -> 70 % en 4 s (sens +), pause 1 s, rampe 0 -> 70 % en 4 s (sens -), puis STOP
    if (!enCours) { enCours = true; debut = millis(); bip(3, 60); Serial.println("PWM POSITIF qui monte : la roue doit aller vers l'AVANT, et son compteur doit MONTER"); }
    uint32_t dt = millis() - debut;
    noInterrupts(); long g = compteG, d = compteD; interrupts();
    int p = (dt < 4000) ? (int)(dt * PWM_MAX / 4000) : (dt < 5000 ? 0 : (dt < 9000 ? -(int)((dt - 5000) * PWM_MAX / 4000) : 0));
    if (mode == 'm') moteurs(p); else if (mode == 'g') { moteur(0, p); moteur(1, 0); } else { moteur(0, 0); moteur(1, p); }
    if (dt >= 9000) { moteurs(0); enCours = false; mode = 's'; Serial.println("Test moteurs fini. STOP."); }
    if (enCours) Serial.printf("t=%4lu ms  puissance %4d %%  enc G %6ld  enc D %6ld\n", dt, p * 100 / 255, g, d);
  }
}
