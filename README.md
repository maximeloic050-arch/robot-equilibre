/*
  ROBOT AUTO-EQUILIBRE - ESP32 (core 3.x) + BNO085 + 2 moteurs N20 500RPM avec encodeurs

  BUDGET DE TEMPS (periode de regulation = 5 ms, 200 Hz)
  ------------------------------------------------------------------
  Element                 Cadence               Duree typique   Contrainte
  ISR encodeurs           ~4000 fronts/s/roue      1-5 µs        IRAM_ATTR, lecture registre + addition seulement
  lireAngle (I2C 400k)    200 Hz                 0.5-1 ms        poste le plus lent ; timeout I2C < watchdog
  lirePosition            200 Hz                    ~1 µs        a chaque cycle (evite un saut de position)
  calculerPID1            200 Hz                  < 50 µs        dt reel mesure (la derivee varie en 1/dt)
  calculerPID2            40 Hz (1/5)             < 50 µs        au moins 5x plus lent que PID1, dt cumule
  commanderMoteurs        200 Hz                   ~ 5 µs        jamais de delay()
  Watchdog capteur        verifie a chaque tour     50 ms        = 10 periodes ; > blocage max de la boucle
  BLE / telemetrie        asynchrone, core 0        20 Hz        callbacks courts, JAMAIS d'acces flash
  Ecriture flash (SAVE)   a la demande  qq ms a     20 ms        uniquement robot a l'arret
  Serial                  87 us par octet        <= 10 Hz        lignes courtes (50 octets = 4 ms)

  La boucle (core 1) scrute le capteur sans jamais ceder la main : pas de delay() quand le robot
  est actif. Le BLE tourne sur l'autre coeur et n'interfere pas avec la regulation.
*/

#include <Wire.h>
#include <Adafruit_BNO08x.h>
#define SDA_PIN 21
#define SCL_PIN 22
#define ADRESSE_BNO 0x4B
#define BNO085_PERIODE_µs 5000   // 200 Hz 

// ---------------- Options de compilation ----------------
#define TEST_ENCODEURS   0   // 1 = test encodeurs sans BNO085, 0 = fonctionnement normal
#define SYNC_SUR_CAPTEUR 1   // 1 = calcul a chaque nouvelle mesure ; 0 = periode fixe 5 ms (ancien comportement)
#define DIAG_SERIE       1   // 1 = affiche angle/sp1/out1/position a 10 Hz sur le port serie

float angle = 0.0f;      // angle en degrés en avant -, en arrière +
Adafruit_BNO08x bno085;

// Gestionnaire de cartes esp32 espressif 3.x
int pinGvit = 5;      //PWMA
int pinGav = 4;       //AIN2 t
int pinGar = 13;      //AIN1
int pinDvit = 14;     //PWMB
int pinDav = 15;      //BIN1
int pinDar = 16;      //BIN2
int freq = 20000;     // 20 kHz
int resolution = 8;   // 0..255

// ---------------- PID1 : angle -> moteurs ----------------
volatile float pv1        = 0.0f;  // Valeur pour télémétrie BLE
float sp1                 = 0.0f;  // Consigne d'angle effective (calculée, NON réglable directement)
volatile float kp1 = 0.0f;        // Paramètre réglable par BLE
volatile float ki1 = 0.0f;         // Paramètre réglable par BLE
volatile float kd1 = 0.0f;         // Paramètre réglable par BLE
float erreur1             = 0.0f;
float pv1_precedente      = 0.0f;  // dérivée sur la mesure (pas de coup de dérivée si sp1 change)
float integrale1          = 0.0f;
float integrale1_max      = 200.0f;
float derivee1            = 0.0f;
volatile float out1       = 0.0f;  // Valeur pour télémétrie BLE
int pwm;
int pwm_mort = 30;
volatile float angle_cible = 0.0f; // Paramètre réglable par BLE (clé SP1) : angle d'équilibre
float angle_desarmement      = 30.0f;
unsigned long memo_tps   = 0;

// Chien de garde capteur : si aucune mesure depuis ce délai, moteurs coupés
const unsigned long TIMEOUT_CAPTEUR_MS = 50;
unsigned long derniere_mesure_ms = 0;   // 0 = aucune mesure reçue -> moteurs coupés

// Réarmement sécurisé : les moteurs ne démarrent (ou ne redémarrent après une chute)
// que lorsque le robot est tenu presque à son angle d'équilibre (sp1 ± angle_rearmement)
const float angle_rearmement = 3.0f;
volatile bool actif = false;

// Sauvegarde flash différée : demandée par BLE (core 0), exécutée par loop() (core 1) robot à l'arrêt
volatile bool demandeSauvegarde = false;

#define ENC_G_A 33
#define ENC_G_B 32
#define ENC_D_A 27
#define ENC_D_B 23
const float pulsesParTourDeRoue = 1400.0f;      // 7 pulses/tour de moteur × 4 fronts × réducteur 50
const float circonférenceMM     = 188.496f;     // Circonférence roue diam60mm = π × 60
const float mmParPulse    = 0.134639685f;       // mm/pulse = Circonférence / pulsesParTourDeRoue
volatile long enc_ticks_G = 0;
volatile long enc_ticks_D = 0;
float angle_cible_max  = 8.0f;                  // correction max du PID2 (degrés)
const int RATIO_BOUCLE_EXT = 5;                 // PID2 à 200/5 = 40 Hz
float position           = 0.0f;                // mm
int   compteur_ext          = 0;
float dt_ext_cumul          = 0.0f;
long  ticks_G_precedent     = 0;
long  ticks_D_precedent     = 0;

// ---------------- PID2 : position -> correction de consigne d'angle ----------------
// Unités : erreur en mm, sortie en degrés
// Tous à 0 = PID2 désactivé (bypass) pour régler le PID1 d'abord
float pv2 = 0.0f;
float sp2 = 0.0f;
volatile float kp2 = 0.0f;   // réglable par BLE (KP2)
volatile float ki2 = 0.0f;   // réglable par BLE (KI2)
volatile float kd2 = 0.0f;   // réglable par BLE (KD2)
float erreur2            = 0.0f;
float pv2_precedente     = 0.0f;
float integrale2         = 0.0f;
float integrale2_max     = 500.0f;   // mm·s
float derivee2           = 0.0f;
float out2               = 0.0f;

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>

#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_RX_UUID "6E400002-B5A3-F393-E0A9-E50E24DCCA9E" // téléphone -> ESP32
#define CHAR_TX_UUID "6E400003-B5A3-F393-E0A9-E50E24DCCA9E" // ESP32 -> téléphone

BLECharacteristic *txChar;
volatile bool connected = false;
SemaphoreHandle_t btMutex;
Preferences prefs;

volatile bool telemetryOn = false;
volatile int telemetryHz = 20;
//------------------------------------------------------------------------
// ISR encodeurs : le plus court possible, en IRAM, sans appel de fonction
void IRAM_ATTR isrEncGA()
{
  uint32_t reg = REG_READ(GPIO_IN1_REG);
  uint8_t a = (reg >> (ENC_G_A - 32)) & 0x1;
  uint8_t b = (reg >> (ENC_G_B - 32)) & 0x1;
  enc_ticks_G += (a == b) ? 1 : -1;
}
void IRAM_ATTR isrEncGB()
{
  uint32_t reg = REG_READ(GPIO_IN1_REG);
  uint8_t a = (reg >> (ENC_G_A - 32)) & 0x1;
  uint8_t b = (reg >> (ENC_G_B - 32)) & 0x1;
  enc_ticks_G += (a == b) ? -1 : 1;
}
void IRAM_ATTR isrEncDA()
{
  uint32_t reg = REG_READ(GPIO_IN_REG);
  uint8_t a = (reg >> ENC_D_A) & 0x1;
  uint8_t b = (reg >> ENC_D_B) & 0x1;
  enc_ticks_D += (a == b) ? 1 : -1;
}
void IRAM_ATTR isrEncDB()
{
  uint32_t reg = REG_READ(GPIO_IN_REG);
  uint8_t a = (reg >> ENC_D_A) & 0x1;
  uint8_t b = (reg >> ENC_D_B) & 0x1;
  enc_ticks_D += (a == b) ? -1 : 1;
}
//------------------------------------------------------------------------
void reply(const String &s)
{
  if (!connected) return;
  xSemaphoreTake(btMutex, portMAX_DELAY);
  txChar->setValue((uint8_t *)s.c_str(), s.length());
  txChar->notify();
  xSemaphoreGive(btMutex);
}
//------------------------------------------------------------------------
void sauvegarderParametres()      // appelée uniquement par loop(), robot à l'arrêt
{
  prefs.putFloat("KP1", kp1);
  prefs.putFloat("KI1", ki1);
  prefs.putFloat("KD1", kd1);
  prefs.putFloat("SP1", angle_cible);
  prefs.putFloat("KP2", kp2);
  prefs.putFloat("KI2", ki2);
  prefs.putFloat("KD2", kd2);
}
//------------------------------------------------------------------------
void handleCommand(String cmd)    // exécutée dans la tâche BLE (core 0) : doit rester courte
{
  cmd.trim();

  if (cmd.length() == 0) return;

  if (cmd == "?")
  {
    reply("KP1=" + String(kp1, 3) + " KI1=" + String(ki1, 3) +
          " KD1=" + String(kd1, 3) + " SP1=" + String(angle_cible, 3) +
          " KP2=" + String(kp2, 3) + " KI2=" + String(ki2, 3) +
          " KD2=" + String(kd2, 3) +
          " HZ=" + String(telemetryHz) + "\n");
    return;
  }

  if (cmd == "SAVE")
  {
    // Pas d'écriture flash ici : elle suspendrait le code exécuté depuis la flash (donc loop)
    if (actif)
    {
      reply("Robot actif : couchez-le avant SAVE\n");
      return;
    }
    demandeSauvegarde = true;       // loop() fera l'écriture et répondra
    return;
  }

  if (cmd == "TLM=1") {
    telemetryOn = true;
    reply("Telemetrie ON\n");
    return;
  }

  if (cmd == "TLM=0") {
    telemetryOn = false;
    reply("Telemetrie OFF\n");
    return;
  }

  int eq = cmd.indexOf('=');

  if (eq < 1) {
    reply("Commande inconnue\n");
    return;
  }

  String key = cmd.substring(0, eq);
  key.trim();
  key.toUpperCase();
  float val = cmd.substring(eq + 1).toFloat();

  if      (key == "KP1") kp1 = constrain(val, 0, 100);
  else if (key == "KI1") ki1 = constrain(val, 0, 50);
  else if (key == "KD1") kd1 = constrain(val, 0, 20);
  else if (key == "SP1") angle_cible = constrain(val, -10, 10);
  else if (key == "KP2") kp2 = constrain(val, 0, 0.2f);
  else if (key == "KI2") ki2 = constrain(val, 0, 0.05f);
  else if (key == "KD2") kd2 = constrain(val, 0, 0.5f);
  else if (key == "HZ") telemetryHz = constrain((int)val, 1, 50);
  else {
    reply("Parametre inconnu\n");
    return;
  }

  reply("OK " + key + "=" + String(val, 4) + "\n");
}
//------------------------------------------------------------------------
class ServerCB : public BLEServerCallbacks
{
    void onConnect(BLEServer *s) {
      connected = true;
    }
    void onDisconnect(BLEServer *s) {
      connected = false;
      telemetryOn = false;
      BLEDevice::startAdvertising();
    }
};
//------------------------------------------------------------------------
class RxCB : public BLECharacteristicCallbacks
{
    void onWrite(BLECharacteristic *c)
    {
      handleCommand(String(c->getValue().c_str()));
    }
};
//------------------------------------------------------------------------
void telemetryTask(void *pv)
{
  char buf[32];
  for (;;)
  {
    if (telemetryOn && connected)
    {
      //int n = snprintf(buf, sizeof(buf), "%.2f,%.0f\n", (float)pv1, (float)out1);
      int n = snprintf(buf, sizeof(buf), "%.2f,%.0f\n", (float)pv1, (float)sp1);
      xSemaphoreTake(btMutex, portMAX_DELAY);
      txChar->setValue((uint8_t *)buf, n);
      txChar->notify();
      xSemaphoreGive(btMutex);
    }
    vTaskDelay(pdMS_TO_TICKS(1000 / telemetryHz));
  }
}
//------------------------------------------------------------------------
void bleBegin()
{
  btMutex = xSemaphoreCreateMutex();

  prefs.begin("pid", false);
  kp1 = prefs.getFloat("KP1", kp1);
  ki1 = prefs.getFloat("KI1", ki1);
  kd1 = prefs.getFloat("KD1", kd1);
  angle_cible = prefs.getFloat("SP1", angle_cible);
  kp2 = prefs.getFloat("KP2", kp2);
  ki2 = prefs.getFloat("KI2", ki2);
  kd2 = prefs.getFloat("KD2", kd2);

  BLEDevice::init("SelfBalancingMARTI");
  BLEDevice::setMTU(185);

  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCB());

  BLEService *service = server->createService(SERVICE_UUID);

  txChar = service->createCharacteristic(CHAR_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());

  BLECharacteristic *rxChar = service->createCharacteristic(
                                CHAR_RX_UUID,
                                BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rxChar->setCallbacks(new RxCB());

  service->start();
  BLEDevice::getAdvertising()->addServiceUUID(SERVICE_UUID);
  BLEDevice::startAdvertising();

  xTaskCreatePinnedToCore(telemetryTask, "tlm", 4096, NULL, 1, NULL, 0);
}
//-----------------------------------------------------------------
void initialiserEncodeurs()
{
  pinMode(ENC_G_A, INPUT_PULLUP);
  attachInterrupt(ENC_G_A, isrEncGA, CHANGE);

  pinMode(ENC_G_B, INPUT_PULLUP);
  attachInterrupt(ENC_G_B, isrEncGB, CHANGE);

  pinMode(ENC_D_A, INPUT_PULLUP);
  attachInterrupt(ENC_D_A, isrEncDA, CHANGE);

  pinMode(ENC_D_B, INPUT_PULLUP);
  attachInterrupt(ENC_D_B, isrEncDB, CHANGE);
}
//-----------------------------------------------------------------
bool activerRapport()
{
  return bno085.enableReport(SH2_GAME_ROTATION_VECTOR, BNO085_PERIODE_µs);
}
//-----------------------------------------------------------------
void initialiserBNO085()
{
  Wire.begin(SDA_PIN, SCL_PIN);

  if (!bno085.begin_I2C(ADRESSE_BNO, &Wire))
  {
    Serial.println("ERREUR : BNO085 non detecte !");
    while (1) delay(1000);
  }
  Serial.println("BNO085 detecte.");

  // Après begin_I2C : la bibliothèque peut réinitialiser le bus, on fixe donc l'horloge ensuite
  Wire.setClock(400000);
  // Un échange I2C bloqué ne doit pas durer autant que le chien de garde (50 ms),
  // sinon les moteurs resteraient sur leur dernière commande pendant le blocage
  Wire.setTimeOut(20);
  Serial.printf("I2C : %lu Hz\n", (unsigned long)Wire.getClock());

  if (!activerRapport())
  {
    Serial.println("ERREUR : impossible d'activer Game Rotation Vector !");
    while (1) delay(1000);
  }
  Serial.println("BNO085 : Game Rotation Vector active.");
}
//-----------------------------------------------------------------
bool lireAngle()     // Retourne true si au moins une nouvelle mesure d'angle a été reçue
{
  bool nouvelle = false;

  if (bno085.wasReset())          // après un reset du capteur, on réactive le rapport
  {
    Serial.println("BNO085 reset -> reactivation du rapport");
    activerRapport();
  }

  sh2_SensorValue_t valeur;
  while (bno085.getSensorEvent(&valeur))
  {
    if (valeur.sensorId == SH2_GAME_ROTATION_VECTOR)
    {
      float qw0 = valeur.un.gameRotationVector.real;
      float qx0 = valeur.un.gameRotationVector.i;
      float qy0 = valeur.un.gameRotationVector.j;
      float qz0 = valeur.un.gameRotationVector.k;

      // Correction du montage tête en bas : rotation de 180° autour de X
      float qw = -qx0;
      float qx =  qw0;
      float qy =  qz0;
      float qz = -qy0;

      float sinr_cosp = 2.0f * (qw * qx + qy * qz);
      float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
      angle = atan2f(sinr_cosp, cosr_cosp) * RAD_TO_DEG;

      derniere_mesure_ms = millis();   // mesure valide reçue
      nouvelle = true;
    }
  }
  return nouvelle;
}
//-----------------------------------------------------------------
void lirePosition()
{
  // Deux entiers 32 bits alignés : lecture atomique sur ESP32, inutile de couper les interruptions
  // (ce qui retarderait les ISR des encodeurs)
  long tG = enc_ticks_G;
  long tD = enc_ticks_D;

  long delta_G = tG - ticks_G_precedent;  // diminue en avant
  long delta_D = tD - ticks_D_precedent;  // diminue en avant

  ticks_G_precedent = tG;
  ticks_D_precedent = tD;

  float delta = -((delta_G + delta_D) * 0.5f) * mmParPulse;
  position += delta;     //mm     grandit en avant
}
//-----------------------------------------------------------------
void calculerPID1(float dt_s)
{
  pv1 = angle;
  erreur1 = sp1 - pv1;
  integrale1 += erreur1 * dt_s;
  integrale1  = constrain(integrale1, -integrale1_max, integrale1_max);
  derivee1  = -(pv1 - pv1_precedente) / dt_s;   // dérivée sur la mesure
  out1 =  kp1 * erreur1 + ki1 * integrale1 + kd1 * derivee1;
  pv1_precedente = pv1;
}
//-----------------------------------------------------------------
void calculerPID2(float dt_s)
{
  // PID2 inactif si robot à l'arrêt ou si tous les gains sont nuls (bypass pour régler le PID1)
  if (!actif || (kp2 == 0.0f && ki2 == 0.0f && kd2 == 0.0f))
  {
    integrale2 = 0.0f;
    out2 = 0.0f;
    pv2_precedente = position;
    sp1 = angle_cible;
    return;
  }

  pv2 = position;
  erreur2 = sp2 - pv2;
  integrale2 += erreur2 * dt_s;
  integrale2 = constrain(integrale2, -integrale2_max, integrale2_max);
  derivee2 = -(pv2 - pv2_precedente) / dt_s;     // = -vitesse (mm/s), dérivée sur la mesure
  out2 = kp2 * erreur2 + ki2 * integrale2 + kd2 * derivee2;
  pv2_precedente = pv2;

  float correction = constrain(-out2, -angle_cible_max, angle_cible_max);
  sp1 = angle_cible + correction;
}
//-----------------------------------------------------------------
void  initialiserMoteurs()
{
  pinMode(pinGav, OUTPUT); pinMode(pinGar, OUTPUT);
  ledcAttach(pinGvit, freq, resolution);

  pinMode(pinDav, OUTPUT); pinMode(pinDar, OUTPUT);
  ledcAttach(pinDvit, freq, resolution);
}
//-----------------------------------------------------------------
void commanderMoteurs(float commande)
{
  pwm = (int)abs(commande);
  pwm = constrain(pwm, 0, 255);
  if (pwm > 0 && pwm < pwm_mort) pwm = pwm_mort;

  if (commande > 0)
  {
    digitalWrite(pinGav, HIGH); digitalWrite(pinGar, LOW);
    ledcWrite(pinGvit, pwm);

    digitalWrite(pinDav, HIGH); digitalWrite(pinDar, LOW);
    ledcWrite(pinDvit, pwm);
  }
  else
  {
    digitalWrite(pinGav, LOW); digitalWrite(pinGar, HIGH);
    ledcWrite(pinGvit, pwm);

    digitalWrite(pinDav, LOW); digitalWrite(pinDar, HIGH);
    ledcWrite(pinDvit, pwm);
  }
}
//-----------------------------------------------------------------
void arreterMoteurs()
{
  digitalWrite(pinGav, LOW); digitalWrite(pinGar, LOW);
  ledcWrite(pinGvit, 0);

  digitalWrite(pinDav, LOW); digitalWrite(pinDar, LOW);
  ledcWrite(pinDvit, 0);
}
//-----------------------------------------------------------------
void setup()
{
  Serial.begin(115200);
  bleBegin();
#if !TEST_ENCODEURS
  initialiserBNO085();
#endif
  initialiserEncodeurs();
  initialiserMoteurs();
  memo_tps = micros();
}
//-----------------------------------------------------------------
void loop()
{
#if TEST_ENCODEURS
  static unsigned long dernier = 0;
  if (millis() - dernier > 200)
  {
    dernier = millis();
    Serial.printf("G=%ld D=%ld\n", enc_ticks_G, enc_ticks_D);
  }
  return;
#endif

  // Sauvegarde flash différée : l'écriture bloque quelques ms, donc robot à l'arrêt uniquement
  if (demandeSauvegarde)
  {
    demandeSauvegarde = false;
    if (actif)
    {
      reply("SAVE annule : robot actif\n");
    }
    else
    {
      sauvegarderParametres();
      reply("Sauvegarde OK\n");
    }
  }

#if SYNC_SUR_CAPTEUR
  bool nouvelle = lireAngle();                     // scrute le capteur en continu
#else
  bool nouvelle = false;                           // ancien comportement : période fixe
  if ((micros() - memo_tps) >= BNO085_PERIODE_µs)
  {
    lireAngle();
    nouvelle = true;
  }
#endif

  // Chien de garde capteur
  // Aucune mesure valide depuis TIMEOUT_CAPTEUR_MS (ou jamais reçue) -> moteurs coupés
  if (derniere_mesure_ms == 0 || (millis() - derniere_mesure_ms) > TIMEOUT_CAPTEUR_MS)
  {
    actif = false;                 // il faudra se réarmer après la panne
    arreterMoteurs();
    integrale1 = 0.0f;
    out1 = 0.0f;
    sp1 = angle_cible;
    delay(1);   // évite de saturer le bus I2C pendant une panne capteur
    return;
  }

  if (!nouvelle)
  {
    delayMicroseconds(200);        // attente courte : on reste réactif sans saturer l'I2C
    return;
  }

  unsigned long maintenant = micros();
  float dt_s = (maintenant - memo_tps) / 1000000.0f;
  memo_tps = maintenant;
  dt_s = constrain(dt_s, 0.0005f, 0.02f);   // protège contre un dt aberrant

  lirePosition();                  // à chaque cycle : ticks_precedent toujours à jour

  // État actif / réarmement
  if (fabsf(angle) > angle_desarmement)
  {
    actif = false;                 // robot tombé
  }
  else if (!actif && fabsf(angle - sp1) < angle_rearmement)
  {
    actif = true;                  // robot tenu droit : on (re)démarre proprement
    integrale1 = 0.0f;
    pv1_precedente = angle;        // évite un pic de dérivée au démarrage
    position = 0.0f;               // nouvelle origine de position
    integrale2 = 0.0f;
    pv2_precedente = 0.0f;
    compteur_ext = 0;
    dt_ext_cumul = 0.0f;
  }

  // Boucle externe (position) à 1/RATIO_BOUCLE_EXT de la boucle interne
  dt_ext_cumul += dt_s;
  compteur_ext++;
  if (compteur_ext >= RATIO_BOUCLE_EXT)
  {
    calculerPID2(dt_ext_cumul);
    compteur_ext = 0;
    dt_ext_cumul = 0.0f;
  }

  calculerPID1(dt_s);              // toujours calculé (pv1 sert à la télémétrie)

  if (actif)
  {
    commanderMoteurs(out1);
  }
  else
  {
    arreterMoteurs();
    integrale1     = 0.0f;
    pv1_precedente = pv1;
    out1           = 0.0f;
    sp1            = angle_cible;  // consigne propre pour le prochain réarmement
  }

#if DIAG_SERIE
  // 10 Hz et ligne courte (~50 octets) : n'occupe pas le port plus de ~4 ms et ne bloque pas la boucle
  static unsigned long t_diag = 0;
  if (millis() - t_diag >= 100)
  {
    t_diag = millis();
    Serial.printf("angle=%.2f sp1=%.2f out1=%.0f pos=%.0f actif=%d\n",
                  angle, sp1, out1, position, (int)actif);
  }
#endif
}
