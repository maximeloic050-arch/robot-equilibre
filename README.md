#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>

// 📌 NOTE : Définition des broches I2C pour le capteur BNO085 et de son adresse
const uint8_t sda = 21; 
const uint8_t scl = 22; 
const uint8_t bno_address = 0x4B; 
const uint32_t bno085_period_us = 5000; // Période d'échantillonnage de 5ms (200 Hz)

float angle = 0.0f;
Adafruit_BNO08x bno085;

// 📌 NOTE : Attribution des broches pour le contrôle des moteurs via le driver double pont en H
const uint8_t left_pwm_pin = 5; 
const uint8_t left_fwd_pin = 4; 
const uint8_t left_bck_pin = 13; 
const uint8_t right_pwm_pin = 14; 
const uint8_t right_fwd_pin = 15; 
const uint8_t right_bck_pin = 16; 
const uint32_t pwm_freq_hz = 20000; // Fréquence PWM à 20 kHz (inaudible)
const uint8_t pwm_resolution = 8;   // Résolution de 8 bits (0 à 255)

volatile float angle_meas = 0.0f;
float setpoint = -1.850f; // Consigne d'angle par défaut injectée

// 📌 NOTE : Paramètres du PID primaire (contrôle de l'équilibre / angle)
volatile float kp = 70.0f;
volatile float ki = 0.005f;
volatile float kd = 1.0f;

float error = 0.0f;
float prev_angle = 0.0f; 
float integral = 0.0f;

float integral_max = 200.0f;
float derivative = 0.0f;
volatile float pid_output = 0.0f;   
int32_t pwm = 0;
int32_t pwm_deadzone = 30;   // Seuil minimal pour vaincre les frottements mécaniques
volatile float target_angle = -1.850f; // Angle cible initial
float fall_angle = 30.0f;     // Seuil d'angle au-delà duquel on considère que le robot est tombé
uint32_t last_time_us = 0;

const uint32_t sensor_timeout_ms = 50; // Temps limite sans données avant arrêt de sécurité
uint32_t last_measurement_ms = 0; 

const float rearm_angle = 3.0f; // Angle requis pour réarmer automatiquement le robot
volatile bool active_robo = false; // État d'activité du robot (équilibre actif ou stoppé)

volatile bool save_requested = false; // Indicateur pour sauvegarder en mémoire Flash sans bloquer

// 📌 NOTE : Configuration des broches pour les encodeurs incrémentaux des roues
const uint8_t enc_left_a = 33; 
const uint8_t enc_left_b = 32; 
const uint8_t enc_right_a = 27; 
const uint8_t enc_right_b = 23; 

const float pulses_per_wheel_rev = 815.0f; // Nombre de impulsions par tour mesuré physiquement
const float wheel_diameter_mm = 60.0f;     // Diamètre des roues en millimètres
const float mm_per_pulse = ((float)PI * wheel_diameter_mm) / pulses_per_wheel_rev;

volatile int32_t enc_ticks_left = 0; 
volatile int32_t enc_ticks_right = 0; 

const float max_angle_correction = 8.0f; // Limite de correction d'angle de la boucle de position
const int32_t outer_loop_ratio = 5;     // Rapport de division pour la boucle externe de position (exécute 5 fois moins vite)
float position_mm = 0.0f; 
int32_t outer_loop_counter = 0; 
float outer_dt_sum = 0.0f;
int32_t prev_ticks_left = 0; 
int32_t prev_ticks_right = 0;  

// 📌 NOTE : Paramètres du PID secondaire (contrôle de la position / déplacement)
float position_meas = 0.0f;
float position_setpoint = 0.0f; 
volatile float kp_pos = 0.100f; 
volatile float ki_pos = 0.005f; 
volatile float kd_pos = 0.006f; 
float pos_error = 0.0f; 
float prev_position = 0.0f; 
float pos_integral = 0.0f; 
const float pos_integral_max = 500.0f; // Saturation de l'intégrale de position
float pos_derivative = 0.0f; 
float pos_output = 0.0f;   // Sortie convertie en décalage d'angle (ajoutée au target_angle)

// 📌 NOTE : UUIDs du service Bluetooth Low Energy (BLE) UART (type Nordic UART Service)
const char* service_uuid = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
const char* char_rx_uuid = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";  // Téléphone -> ESP32 (commandes)
const char* char_tx_uuid = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";  // ESP32 -> téléphone (télémétrie)

BLECharacteristic *tx_char;          
volatile bool ble_connected = false; 
SemaphoreHandle_t bt_mutex;          // Sémaphore pour sécuriser les envois Bluetooth simultanés
Preferences prefs;                   // Gestionnaire de stockage permanent (Flash)

volatile bool telemetry_on = false;
volatile int32_t telemetry_hz = 20;

// 📌 NOTE : Interruptions matérielles ultra-rapides (IRAM) pour lire les encodeurs gauche et droit sans perte de pas
void IRAM_ATTR encLeftA_isr()
{
  uint32_t reg = REG_READ(GPIO_IN1_REG);
  uint8_t a = (reg >> (enc_left_a - 32)) & 0x1;
  uint8_t b = (reg >> (enc_left_b - 32)) & 0x1;
  enc_ticks_left += (a == b) ? 1 : -1;
}
void IRAM_ATTR encLeftB_isr()
{
  uint32_t reg = REG_READ(GPIO_IN1_REG);
  uint8_t a = (reg >> (enc_left_a - 32)) & 0x1;
  uint8_t b = (reg >> (enc_left_b - 32)) & 0x1;
  enc_ticks_left += (a == b) ? -1 : 1;
}
void IRAM_ATTR encRightA_isr()
{
  uint32_t reg = REG_READ(GPIO_IN_REG);
  uint8_t a = (reg >> enc_right_a) & 0x1;
  uint8_t b = (reg >> enc_right_b) & 0x1;
  enc_ticks_right += (a == b) ? 1 : -1;
}
void IRAM_ATTR encRightB_isr()
{
  uint32_t reg = REG_READ(GPIO_IN_REG);
  uint8_t a = (reg >> enc_right_a) & 0x1;
  uint8_t b = (reg >> enc_right_b) & 0x1;
  enc_ticks_right += (a == b) ? -1 : 1;
}

// 📌 NOTE : Fonction d'envoi de messages de réponse via BLE
void reply(const String &text)
{
  if (!ble_connected) return;
  xSemaphoreTake(bt_mutex, portMAX_DELAY);
  tx_char->setValue((uint8_t *)text.c_str(), text.length());
  tx_char->notify();
  xSemaphoreGive(bt_mutex);
}

// 📌 NOTE : Sauvegarde des gains et consignes PID dans la mémoire non-volatile (Preferences)
void saveParameters()
{
  prefs.putFloat("KP1", kp);
  prefs.putFloat("KI1", ki);
  prefs.putFloat("KD1", kd);
  prefs.putFloat("SP1", target_angle);
  prefs.putFloat("KP2", kp_pos);
  prefs.putFloat("KI2", ki_pos);
  prefs.putFloat("KD2", kd_pos);
}

// 📌 NOTE : Interpréteur de commandes reçues par Bluetooth (ex: KP1=70, SAVE, TLM=1)
void handleCommand(String cmd)
{
  cmd.trim();
  if (cmd.length() == 0) return;

  if (cmd == "?")
  {
    reply("KP1=" + String(kp, 3) + " KI1=" + String(ki, 3) +
          " KD1=" + String(kd, 3) + " SP1=" + String(target_angle, 3) +
          " KP2=" + String(kp_pos, 3) + " KI2=" + String(ki_pos, 3) +
          " KD2=" + String(kd_pos, 3) +
          " HZ=" + String(telemetry_hz) + "\n");
    return;
  }

  if (cmd == "SAVE")
  {
    if (active_robo)
    {
      reply("Robot active: lay it down before SAVE\n");
      return;
    }
    save_requested = true;        
    return;
  }

  if (cmd == "TLM=1") { telemetry_on = true; reply("Telemetry ON\n"); return; }
  if (cmd == "TLM=0") { telemetry_on = false; reply("Telemetry OFF\n"); return; }

  int eq = cmd.indexOf('=');
  if (eq < 1) { reply("Unknown command\n"); return; }

  String key = cmd.substring(0, eq);
  key.trim();
  key.toUpperCase();
  float val = cmd.substring(eq + 1).toFloat();

  if      (key == "KP1") kp = constrain(val, 0, 100);
  else if (key == "KI1") ki = constrain(val, 0, 50);
  else if (key == "KD1") kd = constrain(val, 0, 20);
  else if (key == "SP1") target_angle = constrain(val, -10, 10);
  else if (key == "KP2") kp_pos = constrain(val, 0, 0.2f);
  else if (key == "KI2") ki_pos = constrain(val, 0, 0.05f);
  else if (key == "KD2") kd_pos = constrain(val, 0, 0.5f);
  else if (key == "HZ")  telemetry_hz = constrain((int)val, 1, 50);
  else { reply("Unknown parameter\n"); return; }

  reply("OK " + key + "=" + String(val, 4) + "\n");
}

// 📌 NOTE : Callbacks de gestion de la connexion/déconnexion BLE
class ServerCB : public BLEServerCallbacks
{
    void onConnect(BLEServer *s) { ble_connected = true; }
    void onDisconnect(BLEServer *s)
    {
      ble_connected = false;
      telemetry_on = false;
      BLEDevice::startAdvertising();   
    }
};

class RxCB : public BLECharacteristicCallbacks
{
    void onWrite(BLECharacteristic *c)
    {
      handleCommand(String(c->getValue().c_str()));
    }
};

// 📌 NOTE : Tâche FreeRTOS dédiée à l'envoi de la télémétrie sur le cœur 0
void telemetryTask(void *pv)
{
  char buf[32];
  for (;;)
  {
    if (telemetry_on && ble_connected)
    {
      int n = snprintf(buf, sizeof(buf), "%.2f,%.0f\n", (float)angle_meas, (float)setpoint);
      xSemaphoreTake(bt_mutex, portMAX_DELAY);
      tx_char->setValue((uint8_t *)buf, n);
      tx_char->notify();
      xSemaphoreGive(bt_mutex);
    }
    vTaskDelay(pdMS_TO_TICKS(1000 / telemetry_hz));
  }
}

// 📌 NOTE : Initialisation du module Bluetooth Low Energy et chargement des paramètres enregistrés
void bleBegin()
{
  bt_mutex = xSemaphoreCreateMutex();

  prefs.begin("pid", false);
  kp = prefs.getFloat("KP1", kp);
  ki = prefs.getFloat("KI1", ki);
  kd = prefs.getFloat("KD1", kd);
  target_angle = prefs.getFloat("SP1", target_angle);
  kp_pos = prefs.getFloat("KP2", kp_pos);
  ki_pos = prefs.getFloat("KI2", ki_pos);
  kd_pos = prefs.getFloat("KD2", kd_pos);

  BLEDevice::init("SelfBalancing");   
  BLEDevice::setMTU(185);

  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCB());

  BLEService *service = server->createService(service_uuid);

  tx_char = service->createCharacteristic(char_tx_uuid, BLECharacteristic::PROPERTY_NOTIFY);
  tx_char->addDescriptor(new BLE2902());

  BLECharacteristic *rx_char = service->createCharacteristic(
                                 char_rx_uuid,
                                 BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx_char->setCallbacks(new RxCB());

  service->start();
  BLEDevice::getAdvertising()->addServiceUUID(service_uuid);
  BLEDevice::startAdvertising();

  xTaskCreatePinnedToCore(telemetryTask, "tlm", 4096, NULL, 1, NULL, 0);
}

// 📌 NOTE : Activation des broches et des interruptions des encodeurs
void initEncoders()
{
  pinMode(enc_left_a, INPUT_PULLUP);
  attachInterrupt(enc_left_a, encLeftA_isr, CHANGE);
  pinMode(enc_left_b, INPUT_PULLUP);
  attachInterrupt(enc_left_b, encLeftB_isr, CHANGE);
  pinMode(enc_right_a, INPUT_PULLUP);
  attachInterrupt(enc_right_a, encRightA_isr, CHANGE);
  pinMode(enc_right_b, INPUT_PULLUP);
  attachInterrupt(enc_right_b, encRightB_isr, CHANGE);
}

bool enableReport()
{
  return bno085.enableReport(SH2_GAME_ROTATION_VECTOR, bno085_period_us);
}

// 📌 NOTE : Initialisation du capteur inertiel BNO085 en I2C à 400kHz
void initBno085()
{
  Wire.begin(sda, scl);

  if (!bno085.begin_I2C(bno_address, &Wire))
  {
    Serial.println("ERROR: BNO085 not found!");
    while (1) delay(1000);
  }
  Serial.println("BNO085 found.");

  Wire.setClock(400000);
  Wire.setTimeOut(20);
  Serial.printf("I2C: %lu Hz\n", (unsigned long)Wire.getClock());

  if (!enableReport())
  {
    Serial.println("ERROR: cannot enable Game Rotation Vector!");
    while (1) delay(1000);
  }
  Serial.println("BNO085: Game Rotation Vector enabled.");
}

// 📌 NOTE : Lecture de l'angle d'inclinaison via les quaternions du BNO085
bool readAngle()
{
  bool new_data = false;

  if (bno085.wasReset())   
  {
    Serial.println("BNO085 reset -> re-enabling report");
    if (!enableReport()) return false;
  }

  sh2_SensorValue_t value;
  while (bno085.getSensorEvent(&value))
  {
    if (value.sensorId == SH2_GAME_ROTATION_VECTOR)
    {
      float qw0 = value.un.gameRotationVector.real;
      float qx0 = value.un.gameRotationVector.i;
      float qy0 = value.un.gameRotationVector.j;
      float qz0 = value.un.gameRotationVector.k;

      float qw = -qx0;
      float qx = qw0;
      float qy = qz0;
      float qz = -qy0;

      float sinr_cosp = 2.0f * (qw * qx + qy * qz);
      float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);

      angle = atan2f(sinr_cosp, cosr_cosp) * RAD_TO_DEG;
      angle_meas = angle;

      last_measurement_ms = millis();
      new_data = true;
    }
  }
  return new_data;
}

// 📌 NOTE : Calcul de la position globale du robot en millimètres d'après les encodeurs
void readPosition()
{
  int32_t ticks_left  = enc_ticks_left;
  int32_t ticks_right = enc_ticks_right;

  int32_t delta_left  = ticks_left  - prev_ticks_left;    
  int32_t delta_right = ticks_right - prev_ticks_right;   

  prev_ticks_left  = ticks_left;
  prev_ticks_right = ticks_right;

  float delta_mm = ((delta_left + delta_right) * 0.5f) * mm_per_pulse;
  position_mm += delta_mm;   
}

// 📌 NOTE : Algorithme PID 1 (Boucle interne : redressement et équilibre de l'angle)
void computePid1(float dt_s)
{
  error = setpoint - angle;
  integral += error * dt_s;
  integral = constrain(integral, -integral_max, integral_max);
  derivative = -(angle - prev_angle) / dt_s;   
  pid_output = kp * error + ki * integral + kd * derivative;
  prev_angle = angle;
}

// 📌 NOTE : Algorithme PID 2 (Boucle externe : gestion de la position et anti-dérive)
void computePid2(float dt_s)
{
  if (!active_robo || (kp_pos == 0.0f && ki_pos == 0.0f && kd_pos == 0.0f))
  {
    pos_integral = 0.0f;
    pos_output = 0.0f;
    prev_position = position_mm;
    setpoint = target_angle;
    return;
  }

  position_meas = position_mm;
  pos_error = position_setpoint - position_meas;
  pos_integral += pos_error * dt_s;
  pos_integral = constrain(pos_integral, -pos_integral_max, pos_integral_max);
  pos_derivative = -(position_meas - prev_position) / dt_s;   
  pos_output = kp_pos * pos_error + ki_pos * pos_integral + kd_pos * pos_derivative;
  prev_position = position_meas;

  float correction = constrain(-pos_output, -max_angle_correction, max_angle_correction);
  setpoint = target_angle + correction;
}

// 📌 NOTE : Initialisation des sorties PWM pour les moteurs
void initMotors()
{
  pinMode(left_fwd_pin, OUTPUT);
  pinMode(left_bck_pin, OUTPUT);
  ledcAttach(left_pwm_pin, pwm_freq_hz, pwm_resolution);

  pinMode(right_fwd_pin, OUTPUT);
  pinMode(right_bck_pin, OUTPUT);
  ledcAttach(right_pwm_pin, pwm_freq_hz, pwm_resolution);
}

// 📌 NOTE : Application de la commande de puissance aux moteurs avec gestion de la zone morte
void driveMotors(float command)
{
  pwm = (int32_t)fabsf(command);
  pwm = constrain(pwm, 0, 255);
  if (pwm > 0 && pwm < pwm_deadzone) pwm = pwm_deadzone;

  if (command > 0)
  {
    digitalWrite(left_fwd_pin, HIGH);  digitalWrite(left_bck_pin, LOW);
    ledcWrite(left_pwm_pin, pwm);

    digitalWrite(right_fwd_pin, HIGH); digitalWrite(right_bck_pin, LOW);
    ledcWrite(right_pwm_pin, pwm);
  }
  else
  {
    digitalWrite(left_fwd_pin, LOW);  digitalWrite(left_bck_pin, HIGH);
    ledcWrite(left_pwm_pin, pwm);

    digitalWrite(right_fwd_pin, LOW);  digitalWrite(right_bck_pin, HIGH);
    ledcWrite(right_pwm_pin, pwm);
  }
}

// 📌 NOTE : Coupure complète des moteurs
void stopMotors()
{
  digitalWrite(left_fwd_pin, LOW);  
  digitalWrite(left_bck_pin, LOW);
  ledcWrite(left_pwm_pin, 0);

  digitalWrite(right_fwd_pin, LOW); 
  digitalWrite(right_bck_pin, LOW);
  ledcWrite(right_pwm_pin, 0);
}

// 📌 NOTE : Configuration initiale exécutée au démarrage de l'ESP32
void setup()
{
  initMotors();      
  stopMotors();      

  Serial.begin(115200);
  bleBegin();
  initEncoders();
  initBno085();      

  last_time_us = micros();
}

// 📌 NOTE : Boucle principale du programme (exécute la lecture capteur, les PID et la commande moteurs)
void loop()
{
  if (save_requested)
  {
    save_requested = false;
    if (active_robo)
    {
      reply("SAVE cancelled: robot active\n");
    }
    else
    {
      saveParameters();
      reply("Saved OK\n");
    }
  }

  bool new_data = readAngle();   

  if (last_measurement_ms == 0 || (millis() - last_measurement_ms) > sensor_timeout_ms)
  {
    active_robo = false;         
    stopMotors();
    integral = 0.0f;
    pid_output = 0.0f;
    setpoint = target_angle;
    delay(1);                    
    return;
  }

  if (!new_data)
  {
    delayMicroseconds(200);      
    return;
  }

  uint32_t now_us = micros();
  float dt_s = (now_us - last_time_us) / 1000000.0f;
  last_time_us = now_us;
  dt_s = constrain(dt_s, 0.0005f, 0.02f);   

  readPosition();                

  // 📌 NOTE : Logique de détection de chute et de réarmement automatique du robot
  if (fabsf(angle) > fall_angle)
  {
    active_robo = false;         
  }
  else if (!active_robo && fabsf(angle - setpoint) < rearm_angle)
  {
    active_robo = true;          
    integral = 0.0f;
    prev_angle = angle;          
    position_mm = 0.0f;          
    pos_integral = 0.0f;
    prev_position = 0.0f;
    outer_loop_counter = 0;
    outer_dt_sum = 0.0f;
  }

  outer_dt_sum += dt_s;
  outer_loop_counter++;
  if (outer_loop_counter >= outer_loop_ratio)
  {
    computePid2(outer_dt_sum);
    outer_loop_counter = 0;
    outer_dt_sum = 0.0f;
  }

  computePid1(dt_s);

  if (active_robo)
  {
    driveMotors(-pid_output); 
  }
  else
  {
    stopMotors();
    integral = 0.0f;
    prev_angle = angle;
    pid_output = 0.0f;
    setpoint = target_angle;     
  }
}
