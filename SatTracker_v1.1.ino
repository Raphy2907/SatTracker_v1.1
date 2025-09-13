#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <TMC2209.h>
#include <Adafruit_BNO08x.h>

#define RX_TMC 16
#define TX_TMC 17

#define BNO085_RX 23
#define BNO085_TX 22

#define EN_Hori 32
#define EN_Verti 26
#define LED_1 19
#define LED_2 18

#define INDEX_HORI 34
#define INDEX_VERTI 35

#define BNO08X_RESET 21

#define SATMOUNT_UUID "23d38c42-ca61-4f21-811a-2ebf20b1fe3f"
#define FERNSTEUER_UUID "59cc30a6-ba63-4fda-9e62-279244235c46"
#define TRACKPASS_UUID "94a2502c-af75-4247-9ed4-f6b3668de37d"
#define STATUS_UUID "7baa50c6-0d2d-417d-8607-ac1f85d209f7"
#define ALIGN_UUID "c882db6a-5a3a-46a3-ba74-9e1e2f5c71d8"
#define MAXPASSDATA 4000

#define CONNECTION_INTERVAL_MIN 6  // 7.5ms (6 * 1.25ms)
#define CONNECTION_INTERVAL_MAX 6  // 7.5ms
#define SLAVE_LATENCY 0
#define SUPERVISION_TIMEOUT 400  // 4000ms

TMC2209 stepper_hori;
TMC2209 stepper_verti;

BLEServer* pServer = NULL;
BLECharacteristic* FernsteuerCharacteristic = NULL;
BLECharacteristic* TrackCharacteristic = NULL;
BLECharacteristic* StatusCharacteristic = NULL;
BLECharacteristic* AlignCharacteristic = NULL;

HardwareSerial& serialTMC = Serial2;
HardwareSerial& serialBN0 = Serial1;

struct euler_t {
  float yaw;
  float pitch;
  float roll;
} ypr;

Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;
sh2_SensorId_t reportType = SH2_ROTATION_VECTOR;
sh2_SensorId_t reportType1 = SH2_GEOMAGNETIC_ROTATION_VECTOR;
long reportIntervalUs = 500000;

//Variablen für die Nachverfolgung der aktuellen Datenpunkte im Position-Data Struct
uint16_t track_i = 0, tracking_index = 0;
uint16_t anzahl_datapoints = 0;
uint8_t anzahl_linksdrehung = 0;
uint8_t anzahl_rechtsdrehung = 0;
uint8_t x = 0;
const uint8_t microsteps_hori = 2, microsteps_verti = 2;
int8_t azi_drehrichtung = 0, ele_drehrichtung = 0;
int32_t indexCountHori = 0, indexCountVerti = 0, indexCountHoriAuslesen = 0, indexCountVertiAuslesen = 0;

bool deviceConnected = false;
bool oldDeviceConnected = false;
bool calibrated = false;
bool aufStartposition = false;
bool trackingActive = false, northCalibrationActive = false, calibration_active = false, gotoPositionactive = false;  //Flags welche Bewegung aktuell im Gange ist.
bool data_fertig = false;
bool sendinginPorgress = false;
bool ble_newCommand = false, tracknewCommand = false, newStatusCommand = false, newAlignCommand = false;  //Flags für eine neue BLE Message einer der BLE Characteristics
bool print_sensor = true;
bool print_data_ble = true;
bool movementActive = false;
bool motorenStoppen = false;
bool IphoneIsSensor = false, BNO085IsSensor = false, HatKeinenSensor = true;
bool eleFlagNeeeClearence = false, aziFlagNeedsClearence = false;
bool iphone_alignment_active = false, newIphoneSensData = false;

struct FloatPacket {
  float value1;
  float value2;
  float value3;
  float value4;
};

struct Float_Iphonedata {
  float value1;
  float value2;
};

struct BatchPacket {
  FloatPacket packets[16];
};

String value = "", command = "", status_back = "", value_track = "", msg = "", align_value = "";

const int AZ_STEPS_PER_REV = 400;      // Schritte pro Umdrehung (z.B. 1.8° * 16 Microsteps)
const int EL_STEPS_PER_REV = 400;      // Schritte pro Umdrehung
const float AZ_GEAR_RATIO = 69.3636;   // Getriebe-Untersetzung Azimut
const float EL_GEAR_RATIO = 139.1489;  // Getriebe-Untersetzung Elevation
const float aziIndexConvFaktor = 0.146939;
const float eleIndexConvFaktor = 0.072;

// Maximale Geschwindigkeiten (Grad/Sekunde)
const float MAX_AZ_VELOCITY_TRACKING = 20.0;
const float MAX_AZ_VELOCITY_MOVING = 10.0;
const float MAX_AZ_VELOCITY_MOVING_NORTH = 2.5;  // Grad/Sekunde
const float MAX_EL_VELOCITY = 5.0;
const float MAX_EL_VELOCITY_NORTH = 2.5;

float currentAzimuth = 0.0;
float currentAzimuth_mag = 0.0;
float currentElevation = 0.0;
float magneticDeclination = 0.0;
float azi_offset_grv = 0.0;  // Magnetische Deklination für Standort
float speed_azimuth = 0.0;
float speed_elevation = 0.0;
float speed_azimuth_last = 0.0;
float speed_elevation_last = 0.0;
float speed_azi_ramp_set = 0.0;
float speed_ele_ramp_set = 0.0;
float azimuth_iphone = 0.0, elevation_iphone = 0.0;

const float azi_accel = 4.0;
const float ele_accel = 2.5;

unsigned long lastSensorReadTime = 0, SensorReadTime = 0, lastPIDTime = 0, movementLastTime = 0, dt = 0;

struct PositionData {
  float azimuth;
  float elevation;
  float azi_speed;
  float ele_speed;
} __attribute__((packed));

PositionData posData[MAXPASSDATA];

class PIDController {
private:
  float kp, ki, kd;
  float previous_error;
  float integral;
  unsigned long last_time;
  float integral_limit;

public:
  PIDController(float Kp, float Ki, float Kd, float integral_max = 100.0) {
    kp = Kp;
    ki = Ki;
    kd = Kd;
    previous_error = 0.0;
    integral = 0.0;
    last_time = 0;
    integral_limit = integral_max;
  }

  float compute(float setpoint, float input) {
    unsigned long now = millis();
    float dt = (now - last_time) / 1000.0;  // Zeit in Sekunden

    if (last_time == 0 || dt > 2.0) {  // Reset bei zu großer Zeitlücke
      last_time = now;
      return 0.0;
    }

    float error = setpoint - input;

    // Winkel-Fehler normalisieren (shortest path)
    while (error > 180.0) error -= 360.0;
    while (error < -180.0) error += 360.0;

    integral += error * dt;
    // Integral windup prevention
    integral = constrain(integral, -integral_limit, integral_limit);

    float derivative = (error - previous_error) / dt;

    float output = kp * error + ki * integral + kd * derivative;

    previous_error = error;
    last_time = now;

    return output;
  }

  void reset() {
    previous_error = 0.0;
    integral = 0.0;
    last_time = 0;
  }

  void setParams(float Kp, float Ki, float Kd) {
    kp = Kp;
    ki = Ki;
    kd = Kd;
  }
};

PIDController azimuthPID(0.3, 0.01, 0.05, 20.0);    // Kp, Ki, Kd, Integral-Limit
PIDController elevationPID(0.35, 0.01, 0.05, 20.0);  // Angepasst für Stepper

PIDController azimuthPID_position(0.2, 0.005, 0.001, 25.0);    // Kp, Ki, Kd, Integral-Limit
PIDController elevationPID_position(0.4, 0.005, 0.001, 25.0);  // Angepasst für Stepper

class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer, esp_ble_gatts_cb_param_t* param) {
    deviceConnected = true;
    Serial.println("Device Connected!");

    pServer->updateConnParams(param->connect.remote_bda, 7, 7, 2, 400);
  }

  void onDisconnect(BLEServer* pServer) {
    deviceConnected = false;
    Serial.println("Device Disconnected!");
  }
};

class FernsteuerCharcallback : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) {
    command = pCharacteristic->getValue();
    //Serial.println("Received in onWrite: " + value);
    ble_newCommand = true;
    //Serial.println("Flag set, returning from onWrite");
  }
};

class TrackPassCharcallback : public BLECharacteristicCallbacks {

  void onWrite(BLECharacteristic* pCharacteristic) {
    value_track = pCharacteristic->getValue();
    tracknewCommand = true;
  }
};

class StatusCharcallback : public BLECharacteristicCallbacks {

  void onWrite(BLECharacteristic* pCharacteristic) {
    status_back = pCharacteristic->getValue();
    newStatusCommand = true;
  }
};

class AlignCharcallback : public BLECharacteristicCallbacks {

  void onWrite(BLECharacteristic* pCharacteristic) {
    align_value = pCharacteristic->getValue();
    newAlignCommand = true;
  }
};

void setup() {
  Serial.begin(115200);

  pinMode(LED_1, OUTPUT);
  pinMode(LED_2, OUTPUT);
  pinMode(EN_Verti, OUTPUT);
  pinMode(EN_Hori, OUTPUT);

  digitalWrite(EN_Hori, HIGH);
  digitalWrite(EN_Verti, HIGH);
  digitalWrite(LED_1, HIGH);
  digitalWrite(LED_2, HIGH);

  delay(1000);
  digitalWrite(LED_1, LOW);
  delay(1000);
  digitalWrite(LED_2, LOW);
  delay(1000);
  digitalWrite(EN_Hori, LOW);
  digitalWrite(EN_Verti, LOW);

  BLEDevice::init("Test_Server");

  BLEDevice::setMTU(517);

  pServer = BLEDevice::createServer();

  pServer->setCallbacks(new MyServerCallbacks());

  BLEService* pService = pServer->createService(SATMOUNT_UUID);

  FernsteuerCharacteristic = pService->createCharacteristic(FERNSTEUER_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_INDICATE);
  TrackCharacteristic = pService->createCharacteristic(TRACKPASS_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_INDICATE);

  StatusCharacteristic = pService->createCharacteristic(STATUS_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_INDICATE);

  AlignCharacteristic = pService->createCharacteristic(ALIGN_UUID, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_INDICATE);

  FernsteuerCharacteristic->setCallbacks(new FernsteuerCharcallback());
  FernsteuerCharacteristic->addDescriptor(new BLE2902());

  TrackCharacteristic->setCallbacks(new TrackPassCharcallback());
  TrackCharacteristic->addDescriptor(new BLE2902());

  StatusCharacteristic->setCallbacks(new StatusCharcallback());
  StatusCharacteristic->addDescriptor(new BLE2902());

  AlignCharacteristic->setCallbacks(new AlignCharcallback());
  AlignCharacteristic->addDescriptor(new BLE2902());

  pService->start();

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SATMOUNT_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMaxPreferred(0x12);
  BLEDevice::startAdvertising();
  Serial.println("Warte auf eine Verbindung!");

  stepper_hori.setHardwareEnablePin(EN_Hori);
  stepper_hori.setup(serialTMC, 115200, TMC2209::SERIAL_ADDRESS_0, RX_TMC, TX_TMC);
  stepper_hori.setReplyDelay(8);
  // stepper_hori.serialFlush();
  // stepper_hori.setOperationModeToSerial(TMC2209::SERIAL_ADDRESS_0);
  stepper_hori.setMicrostepsPerStep(microsteps_hori);
  stepper_hori.enableAutomaticCurrentScaling();
  stepper_hori.setRMSCurrent(750, 0.11, 0.2);
  stepper_hori.enableStealthChop();

  delay(100);

  stepper_verti.setHardwareEnablePin(EN_Verti);
  stepper_verti.setup(serialTMC, 115200, TMC2209::SERIAL_ADDRESS_2, RX_TMC, TX_TMC);
  stepper_verti.setReplyDelay(8);
  // stepper_hori.serialFlush();
  // stepper_hori.setOperationModeToSerial(TMC2209::SERIAL_ADDRESS_0);
  stepper_verti.setMicrostepsPerStep(microsteps_verti);
  stepper_verti.enableAutomaticCurrentScaling();
  stepper_verti.setRMSCurrent(750, 0.11, 0.2);
  stepper_verti.enableStealthChop();

  delay(100);

  if (stepper_hori.isSetupAndCommunicating()) {
    Serial.println("TMC2209 Azimut: Kommunikation OK");
  } else {
    Serial.println("TMC2209 Azimut: Kommunikationsfehler!");
  }

  if (stepper_verti.isSetupAndCommunicating()) {
    Serial.println("TMC2209 Elevation: Kommunikation OK");
  } else {
    Serial.println("TMC2209 Elevation: Kommunikationsfehler!");
  }

  stepper_hori.enable();
  stepper_verti.enable();
}

void loop() {

  if (tracknewCommand) {
    if (!movementActive) {
      tracknewCommand = false;
      computetrackcommand((uint8_t*)value_track.c_str());
    } else {
      value_track = "";
      sendStatusBLE("STOP SENDING!");
    }
  }

  if (newAlignCommand) {
    newAlignCommand = false;
    compute_alignCommand((uint8_t*)align_value.c_str());
  }

  if (!deviceConnected && oldDeviceConnected) {
    delay(500);  // Kurz warten
    pServer->startAdvertising();
    Serial.println("Start advertising again");
    oldDeviceConnected = deviceConnected;
  }

  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = deviceConnected;
  }
  
  if (BNO085IsSensor) {
    
    if (bno08x.getSensorEvent(&sensorValue)) {
      lastSensorReadTime = millis();
      readSensorData();
    }
  }

  if (IphoneIsSensor) {
    if (millis() - lastSensorReadTime >= 500) {
      lastSensorReadTime = millis();
      noInterrupts();
      indexCountHoriAuslesen = indexCountHori;
      indexCountHori = 0;
      indexCountVertiAuslesen = indexCountVerti;
      indexCountVerti = 0;
      interrupts();

      computeIndexReadings();
    }
  }

  if(movementActive && iphone_alignment_active && newIphoneSensData) {
    newIphoneSensData = false;
    performAlignmentWithIphone();
  }

  if (movementActive && trackingActive && (millis() - lastPIDTime >= 499)) {
    lastPIDTime = millis();
    if (trackingActive) {
      performPIDControl();

      msg = "AP: " + String(currentAzimuth) + " " + String(currentElevation);

      sendValueTrackBLE(msg);
    }
  }

  if (movementActive && northCalibrationActive && (millis() - lastPIDTime >= 499)) {
    lastPIDTime = millis();
    performNorthAlignment();
    msg = "AP: " + String(currentAzimuth) + " " + String(currentElevation);
    sendValueTrackBLE(msg);
  }

  if (movementActive && gotoPositionactive && (millis() - lastPIDTime >= 499)) {
    lastPIDTime = millis();
    performGotoStartPosition();

    msg = "AP: " + String(currentAzimuth) + " " + String(currentElevation);

    sendValueTrackBLE(msg);
  }

  if (movementActive && (millis() - movementLastTime >= 25)) {
    dt = millis() - movementLastTime;
    movementLastTime = millis();
    performRamp(dt);
  }

  if (ble_newCommand) {
    command.trim();
    command.toUpperCase();

    if (command == "START") {
      startTracking();
      command = "";
      sendStatusBLE("Tracking gestartet!");
    } else if (command == "AUSRICHTUNG") {
      gotoStartPosition();
      command = "";
      sendStatusBLE("Ausrichtung gestartet!");
    } else if (command == "STOP") {
      stopTracking();
      command = "";
      sendStatusBLE("Tracking gestoppt!");
    } else if (command == "NORTH") {
      alignToNorth();
      command = "";
      sendStatusBLE("Ausrichtung Norden gestartet!");
    } else if (command == "CALIBRATE") {
      if (!calibrated) {
        if (BNO085IsSensor) {
          Calibration_BNO085();
        } else if (IphoneIsSensor) {
          startCalibrateWithIphone();
        }
        
      } else {
        sendStatusBLE("Compass ist schon kalibriert!");
      }
      command = "";
    } else if (command.startsWith("DECLINATION")) {
      setMagneticDeclination(command);
      command = "";
    } else if (command.startsWith("EU")) {
      String velocity_s = command.substring(2, 5);
      int velocity = velocity_s.toInt();
      speed_elevation = (float)velocity;
      movementActive = true;
      command = "";
    } else if (command.startsWith("ED")) {
      String velocity_s = command.substring(2, 5);
      int velocity = velocity_s.toInt();

      speed_elevation = (float)-(velocity);
      movementActive = true;
      command = "";
    } else if (command.startsWith("AR")) {
      String velocity_s = command.substring(2, 5);
      int velocity = velocity_s.toInt();

      speed_azimuth = (float)velocity;
      movementActive = true;
      command = "";
    } else if (command.startsWith("AL")) {
      String velocity_s = command.substring(2, 5);
      int velocity = velocity_s.toInt();
      speed_azimuth = (float)-(velocity);
      movementActive = true;
      command = "";
    } else if (command.startsWith("ENABLE")) {
      enableMotors();
      sendStatusBLE("Motoren enabled!");
    } else if (command.startsWith("DISABLE")) {
      disableMotors();
      sendStatusBLE("Motoren disabled!");
    } else if (command == "STMOTOR") {
      motorenStoppen = true;
      speed_azimuth = 0.0;
      speed_elevation = 0.0;
      sendStatusBLE("Motoren gestoppt!");
    } else if (command == "TOGGLEBLE") {
      toggle_printBLE();
    } else if(command.startsWith("SSFO:")) {
      String type = command.substring(5, 11);
      Serial.println(type);

      if (type == "IPHONE") {
        IphoneIsSensor = setIphoneSensorActive();
      } else if (type == "BNO085") {
        BNO085IsSensor = setBNOSensorActive();
        Serial.println(BNO085IsSensor);
      }


    } else {
      sendStatusBLE("Unbekannter Befehl");
    }
    ble_newCommand = false;
  }
}

void computetrackcommand(uint8_t* data) {
  if (value_track.length() == 256) {
    data_fertig = false;
    float azimuth, elevation, azi_speed, ele_speed;
    float* floatData = (float*)data;

    for (int i = 0; i < 64; i += 4) {
      posData[track_i].azimuth = floatData[i];
      posData[track_i].azi_speed = floatData[i + 1];
      posData[track_i].elevation = floatData[i + 2];
      posData[track_i].ele_speed = floatData[i + 3];

      track_i = track_i + 1;
    }

    value_track = "";

  } else if (value_track == "FERTIG") {
    value_track = "";

    track_i = 0;
    sendValueTrackBLE("DATA RECEIVED");

    delay(10);

    String msg = String(posData[0].elevation);

    sendStatusBLE(msg);

    data_fertig = true;

  } else if (value_track.startsWith("ANZAHL")) {

    int spaceIndex = value_track.indexOf(' ');
    if (spaceIndex != -1) {
      anzahl_datapoints = value_track.substring(spaceIndex + 1).toInt();
    } else {
      anzahl_datapoints = track_i;
    }
    value_track = "";
    String msg = "Anzahl Datenpunkt: " + String(anzahl_datapoints);
    sendStatusBLE(msg);
  }
}

void compute_alignCommand(uint8_t* data) {
  if (align_value.length() == 8) {
    float* floatIphone = (float*)data;

    azimuth_iphone = floatIphone[0];
    elevation_iphone = floatIphone[1];

    //Serial.printf("IPhoneData Azimuth: %.2f, Elevation: %.2f\n", azimuth_iphone, elevation_iphone);

    newIphoneSensData = true;

    align_value = "";
  }

}

bool setReports(sh2_SensorId_t reportType, long report_interval) {

  if (!bno08x.enableReport(reportType, report_interval)) {
    return false;
  }
  return true;
}

void quaternionToEuler(float qr, float qi, float qj, float qk, euler_t* ypr, bool degrees = false) {

  float sqr = sq(qr);
  float sqi = sq(qi);
  float sqj = sq(qj);
  float sqk = sq(qk);

  ypr->yaw = atan2(2.0 * (qi * qj + qk * qr), (sqi - sqj - sqk + sqr));
  ypr->pitch = asin(-2.0 * (qi * qk - qj * qr) / (sqi + sqj + sqk + sqr));
  ypr->roll = atan2(2.0 * (qj * qk + qi * qr), (-sqi - sqj + sqk + sqr));

  if (degrees) {
    ypr->yaw *= RAD_TO_DEG;
    ypr->yaw = ypr->yaw * -1;
    ypr->pitch *= RAD_TO_DEG;
    ypr->roll *= RAD_TO_DEG;
  }
}

void quaternionToEulerRV(sh2_RotationVectorWAcc_t* rotational_vector, euler_t* ypr, bool degrees = false) {
  quaternionToEuler(rotational_vector->real, rotational_vector->i, rotational_vector->j, rotational_vector->k, ypr, degrees);
}

void quaternionToEulerRVoA(sh2_RotationVector_t* rotational_vector, euler_t* ypr, bool degrees = false) {
  quaternionToEuler(rotational_vector->real, rotational_vector->i, rotational_vector->j, rotational_vector->k, ypr, degrees);
}

void readSensorData() {
  switch (sensorValue.sensorId) {
    case SH2_ARVR_STABILIZED_RV:
      quaternionToEulerRV(&sensorValue.un.arvrStabilizedRV, &ypr, true);
      currentElevation = ypr.roll;  // -90° bis +90°
      currentAzimuth = ypr.yaw;
      currentAzimuth += azi_offset_grv;
      currentAzimuth += magneticDeclination;
      if (currentAzimuth < 0) currentAzimuth += 360.0;  // 0-360° Bereich
      if (currentAzimuth >= 360.0) {
        currentAzimuth -= 360.0;
        anzahl_linksdrehung += 1;
        anzahl_rechtsdrehung -= 1;
      }
      if (currentAzimuth < 0.0) {
        currentAzimuth += 360.0;
        anzahl_linksdrehung -= 1;
        anzahl_rechtsdrehung += 1;
      }
      break;
    case SH2_ROTATION_VECTOR:
      quaternionToEulerRV(&sensorValue.un.rotationVector, &ypr, true);
      currentElevation = ypr.roll;  // -90° bis +90°
      currentAzimuth = ypr.yaw;
      currentAzimuth -= azi_offset_grv;
      currentAzimuth += magneticDeclination;
      if (currentAzimuth < 0) currentAzimuth += 360.0;  // 0-360° Bereich
      if (currentAzimuth >= 360.0) {
        currentAzimuth -= 360.0;
        anzahl_linksdrehung += 1;
        anzahl_rechtsdrehung -= 1;
      }
      if (currentAzimuth < 0.0) {
        currentAzimuth += 360.0;
        anzahl_linksdrehung -= 1;
        anzahl_rechtsdrehung += 1;
      }
      break;
    case SH2_GEOMAGNETIC_ROTATION_VECTOR:
      quaternionToEulerRV(&sensorValue.un.geoMagRotationVector, &ypr, true);
      currentAzimuth_mag = ypr.yaw;
      if (currentAzimuth_mag < 0) currentAzimuth_mag += 360.0;
      break;
    case SH2_GAME_ROTATION_VECTOR:
      quaternionToEulerRVoA(&sensorValue.un.gameRotationVector, &ypr, true);
      break;
  }

  //Serial.printf("Accuracy: %d\n", sensorValue.status);
  //Serial.printf("Sensor - Az: %.2f°, Az_mag: %.2f°, El: %.2f°, Azioffset: %.2f\n", currentAzimuth, currentAzimuth_mag, currentElevation, azi_offset_grv);
}

void startCalibrateWithIphone() {
  iphone_alignment_active = true;
  movementActive = true;

  stepper_hori.setRMSCurrent(100, 0.11, 0.2);
  stepper_verti.setRMSCurrent(100, 0.11, 0.2);

  enableMotors();

  azimuthPID_position.reset();
  elevationPID_position.reset();

}

void performAlignmentWithIphone() {
  float targetAzimuth = 0.0;    // Norden
  float targetElevation = 0.0;  // Horizont

  float azimuthOutput = azimuthPID_position.compute(targetAzimuth, azimuth_iphone);
  float elevationOutput = elevationPID_position.compute(targetElevation, elevation_iphone);

  speed_azimuth = constrain(azimuthOutput, -MAX_AZ_VELOCITY_MOVING_NORTH, MAX_AZ_VELOCITY_MOVING_NORTH);
  speed_elevation = constrain(elevationOutput, -MAX_EL_VELOCITY_NORTH, MAX_EL_VELOCITY_NORTH);

  //msg = "PID: " + String(speed_azimuth) + " " + String(speed_elevation);
  //sendStatusBLE(msg);

  if(azimuth_iphone > 180.0) {
    azimuth_iphone -= 360.0;
  }

  float azError = fabs(targetAzimuth - azimuth_iphone);
  float elError = fabs(targetElevation - elevation_iphone);

  //Serial.printf("Steuerwerte Az: %.2f, Error El: %.2f\n", speed_azimuth, speed_elevation);
  //Serial.printf("Error Az: %.2f, Error El: %.2f\n", azError, elError);

  if (azError < 1.0 && elError < 1.0) {
    setAzimuthVelocity(0);
    setElevationVelocity(0);
    iphone_alignment_active = false;
    movementActive = false;
    speed_azimuth_last = 0.0;
    speed_elevation_last = 0.0;
    speed_azimuth = 0.0;
    speed_elevation = 0.0;

    currentElevation = 0.0;
    currentAzimuth = 0.0;
    currentAzimuth_mag = 0.0;

    calibrated = true;
    sendAlignBLE("COMPASS CALIBRATED");
    sendStatusBLE("Plattform ist nach Norden ausgerichtet");
    //Serial.println("Alignment abgeschlossen!");
  }
}

void Calibration_BNO085() {

  bno08x.hardwareReset();
  delay(1000);
  sh2_setDcdAutoSave(true);

  unsigned long calibrationStart = millis();

  while (millis() - calibrationStart > 1000) {
  }
  setReports(reportType, reportIntervalUs);
  delay(50);
  setReports(reportType1, reportIntervalUs);
  delay(50);

  sh2_CalStatus_t status_cal;
  calibration_active = true;
  sendStatusBLE("BNO085 Kalibrierung wird gestartet!");
  disableMotors();

  stepper_hori.setRMSCurrent(100, 0.11, 0.2);
  stepper_verti.setRMSCurrent(100, 0.11, 0.2);

  enableMotors();

  calibrationStart = millis();
  unsigned long calibrationDuration = 30000;  // 30 Sekunden

  //sh2_startCal(100000);

  digitalWrite(LED_1, HIGH);

  while (millis() - calibrationStart < calibrationDuration) {
    if (bno08x.getSensorEvent(&sensorValue)) {
      lastSensorReadTime = millis();
      readSensorData();
      msg = "AP: " + String(currentAzimuth_mag) + " " + String(currentElevation);
      sendValueTrackBLE(msg);
    }
  }

  digitalWrite(LED_1, LOW);

  calibrationStart = millis();
  calibrationDuration = 10000;  // 30 Sekunden

  digitalWrite(LED_2, HIGH);

  while (millis() - calibrationStart < calibrationDuration) {
    if (bno08x.getSensorEvent(&sensorValue)) {
      lastSensorReadTime = millis();
      readSensorData();
      msg = "AP: " + String(currentAzimuth_mag) + " " + String(currentElevation);
      sendValueTrackBLE(msg);
    }
  }

  digitalWrite(LED_2, LOW);


  setAzimuthVelocity(2.0);

  calibrationStart = millis();
  calibrationDuration = 15000;  // 30 Sekunden

  digitalWrite(LED_1, HIGH);

  while (millis() - calibrationStart < calibrationDuration) {
    if (bno08x.getSensorEvent(&sensorValue)) {
      lastSensorReadTime = millis();
      readSensorData();
      msg = "AP: " + String(currentAzimuth_mag) + " " + String(currentElevation);
      sendValueTrackBLE(msg);
    }
  }

  setAzimuthVelocity(-2.0);

  calibrationStart = millis();
  calibrationDuration = 15000;  // 30 Sekunden

  while (millis() - calibrationStart < calibrationDuration) {
    if (bno08x.getSensorEvent(&sensorValue)) {
      lastSensorReadTime = millis();
      readSensorData();
      msg = "AP: " + String(currentAzimuth_mag) + " " + String(currentElevation);
      sendValueTrackBLE(msg);
    }
  }

  digitalWrite(LED_1, LOW);

  setAzimuthVelocity(0);


  //Serial.println(status_cal);
  String msg = "ACC: " + String(sensorValue.status);
  sendValueTrackBLE(msg);
  calibrated = true;
  sendAlignBLE("COMPASS CALIBRATED");
  sendStatusBLE("BNO085 ist kalibriert!");

  alignToNorth();
}

void alignToNorth() {

  sendStatusBLE("Nordausrichtung wird gestartet");

  if (trackingActive || gotoPositionactive) {
    Serial.println("Stoppe zuerst das Tracking mit STOP");
    return;
  }

  northCalibrationActive = true;
  movementActive = true;

  enableMotors();

  azimuthPID_position.reset();
  elevationPID_position.reset();
}

void performNorthAlignment() {

  float targetAzimuth = 0.0;    // Norden
  float targetElevation = 0.0;  // Horizont

  float differenz_azi = 0.0;

  // PID-Regelung berechnen
  float azimuthOutput = azimuthPID_position.compute(targetAzimuth, currentAzimuth_mag);
  float elevationOutput = elevationPID_position.compute(targetElevation, currentElevation);

  // Geschwindigkeit begrenzen
  speed_azimuth = constrain(azimuthOutput, -MAX_AZ_VELOCITY_MOVING_NORTH, MAX_AZ_VELOCITY_MOVING_NORTH);
  speed_elevation = constrain(elevationOutput, -MAX_EL_VELOCITY_NORTH, MAX_EL_VELOCITY_NORTH);

  //Serial.printf("AZ: %.2f, EL: %.2f\n", currentAzimuth_mag, currentElevation);

  float azError = fabs(targetAzimuth - currentAzimuth_mag);
  float elError = fabs(targetElevation - currentElevation);

  //Serial.printf("Error Az: %.2f, Error El: %.2f\n", azError, elError);

  if (azError < 1.0 && elError < 1.0) {
    setAzimuthVelocity(0);
    setElevationVelocity(0);
    northCalibrationActive = false;
    movementActive = false;
    speed_azimuth_last = 0.0;
    speed_elevation_last = 0.0;
    speed_azimuth = 0.0;
    speed_elevation = 0.0;
    /*
    differenz_azi = currentAzimuth - currentAzimuth_mag;

    if (differenz_azi > 90) {
      float temp_currentAzimuth = currentAzimuth + 360.0;
      differenz_azi = currentAzimuth_mag - temp_currentAzimuth;

    } else if (differenz_azi < -90) {
      float temp_currentAzimuth1 = currentAzimuth_mag + 360.0;
      differenz_azi = temp_currentAzimuth1 - currentAzimuth;
    }

    azi_offset_grv = differenz_azi;
    */
    sendStatusBLE("Plattform ist nach Norden ausgerichtet");

    disableMotors();

    stepper_hori.setRMSCurrent(750, 0.22, 0.2);
    stepper_verti.setRMSCurrent(750, 0.22, 0.2);

    enableMotors();
  }
}

void stopTracking() {
  trackingActive = false;
  movementActive = false;
  calibrated = false;
  tracking_index = 0;
  speed_azimuth_last = 0.0;
  speed_elevation_last = 0.0;
  speed_azimuth = 0.0;
  speed_elevation = 0.0;

  setAzimuthVelocity(0);
  setElevationVelocity(0);

  aufStartposition = false;
  anzahl_datapoints = 0;

  for (int i = 0; i < MAXPASSDATA; i++) {
    posData[i].azi_speed = 0.0;
    posData[i].azimuth = 0.0;
    posData[i].ele_speed = 0.0;
    posData[i].elevation = 0.0;
  }

  sendValueTrackBLE("PASS FIN");

  delay(5);

  sendStatusBLE("Tracking gestoppt!");

  sh2_flush(reportType);
  sh2_flush(reportType1);
}

void startTracking() {
  if (northCalibrationActive) {
    sendStatusBLE("Stoppe zuerst die Nordausrichtung");
    return;
  }

  if (!calibrated) {
    sendStatusBLE("Nicht kalibriert!");
    return;
  }

  if (!aufStartposition) {
    sendStatusBLE("Nicht auf Startposition!");
    return;
  }

  trackingActive = true;
  movementActive = true;

  enableMotors();

  // PID Controller zurücksetzen
  azimuthPID.reset();
  elevationPID.reset();

  //Serial.println("Satelliten-Tracking gestartet!");
}

void performPIDControl() {
  float targetAzimuth = posData[tracking_index].azimuth;
  float targetElevation = posData[tracking_index].elevation;

  float azi_speed = posData[tracking_index].azi_speed;
  float ele_speed = posData[tracking_index].ele_speed;

  float azimuthOutput = azimuthPID.compute(targetAzimuth, currentAzimuth);
  float elevationOutput = elevationPID.compute(targetElevation, currentElevation);

  float azi_speed_end = azi_speed + azimuthOutput;
  float ele_speed_end = ele_speed + elevationOutput;

  //Serial.printf("Azi: %.1f°, Azi: %.2f°/s, Ele: %.1f°, Elespeed: %.2f°/s\n", targetAzimuth, azi_speed, targetElevation, ele_speed);

  speed_azimuth = constrain(azi_speed_end, -MAX_AZ_VELOCITY_TRACKING, MAX_AZ_VELOCITY_TRACKING);
  speed_elevation = constrain(ele_speed_end, -MAX_EL_VELOCITY, MAX_EL_VELOCITY);

  tracking_index = tracking_index + 1;

  if (tracking_index == anzahl_datapoints) {
    stopTracking();
  }
}

void setAzimuthVelocity(float degreesPerSecond) {
  if (abs(degreesPerSecond) < 0.01) {  // Totzone
    stepper_hori.moveAtVelocity(0);
    return;
  }

  float corr_degreesPerSecond = degreesPerSecond * 1.0;

  // Grad/Sekunde in Schritte/Sekunde umrechnen
  float stepsPerDegree = (AZ_STEPS_PER_REV * AZ_GEAR_RATIO) / 360.0;
  int32_t stepsPerSecond = (int32_t)(corr_degreesPerSecond* stepsPerDegree);

  stepper_hori.moveAtVelocity(stepsPerSecond);

  if(IphoneIsSensor) {
    if(corr_degreesPerSecond > 0) {
      azi_drehrichtung = 1;
    } else if(corr_degreesPerSecond < 0) {
      azi_drehrichtung = -1;
    }
  }




}

void setElevationVelocity(float degreesPerSecond) {
  if (abs(degreesPerSecond) < 0.01) {  // Totzone
    stepper_verti.moveAtVelocity(0);
    return;
  }

  float corr_degreesPerSecond = degreesPerSecond * -1.0;

  // Grad/Sekunde in Schritte/Sekunde umrechnen
  float stepsPerDegree = (EL_STEPS_PER_REV * EL_GEAR_RATIO) / 360.0;
  int32_t stepsPerSecond = (int32_t)(corr_degreesPerSecond*stepsPerDegree);

  stepper_verti.moveAtVelocity(stepsPerSecond);

  if(IphoneIsSensor) {
    if(corr_degreesPerSecond < 0) {
      ele_drehrichtung = 1;
    } else if(corr_degreesPerSecond > 0) {
      ele_drehrichtung = -1;
    }
  }
}

void setMagneticDeclination(String command) {
  int spaceIndex = command.indexOf(' ');
  if (spaceIndex != -1) {
    float declination = command.substring(spaceIndex + 1).toFloat();
    magneticDeclination = declination;
    Serial.printf("Magnetische Deklination gesetzt: %.2f°\n", declination);
    Serial.println("(Positiv = Ost, Negativ = West)");
  } else {
    Serial.println("Format: DECLINATION <wert>");
    Serial.println("Beispiel: DECLINATION 2.5 (für 2.5° Ost)");
    Serial.println("Beispiel: DECLINATION -1.2 (für 1.2° West)");
  }
}

void enableMotors() {
  stepper_hori.enable();
  stepper_verti.enable();
  Serial.println("Motoren aktiviert");
}

void disableMotors() {
  setAzimuthVelocity(0);
  setElevationVelocity(0);
  stepper_hori.disable();
  stepper_verti.disable();
  Serial.println("Motoren deaktiviert");
}

void toggle_printBLE() {
  if (print_data_ble == true) {
    print_data_ble = false;
  } else {
    print_data_ble = true;
  }
}

void sendValueTrackBLE(String xyc) {
  if (deviceConnected && print_data_ble) {

    FernsteuerCharacteristic->setValue(xyc.c_str());
    FernsteuerCharacteristic->notify();
    delay(10);
  }
}

void sendStatusBLE(String xyc) {

  if (deviceConnected) {

    //Serial.println("Ich sende den Status!");

    StatusCharacteristic->setValue(xyc.c_str());
    StatusCharacteristic->notify();
    delay(10);
  }
}

void sendAlignBLE(String xyc) {

  if (deviceConnected) {

    //Serial.println("Ich sende den Status!");

    AlignCharacteristic->setValue(xyc.c_str());
    AlignCharacteristic->notify();
    delay(10);
  }
}

void gotoStartPosition() {
  if (trackingActive || northCalibrationActive) {
    sendStatusBLE("Stoppe zuerst das Tracking mit STOP");
    return;
  }
  gotoPositionactive = true;
  movementActive = true;
  enableMotors();

  // PID Controller für Nordausrichtung zurücksetzen
  azimuthPID_position.reset();
  elevationPID_position.reset();
}

void performGotoStartPosition() {

  float targetAzimuth = posData[0].azimuth;      // Norden
  float targetElevation = posData[0].elevation;  // Horizont

  // PID-Regelung berechnen
  float azimuthOutput = azimuthPID_position.compute(targetAzimuth, currentAzimuth);
  float elevationOutput = elevationPID_position.compute(targetElevation, currentElevation);

  // Geschwindigkeit begrenzen
  speed_azimuth = constrain(azimuthOutput, -MAX_AZ_VELOCITY_MOVING, MAX_AZ_VELOCITY_MOVING);
  speed_elevation = constrain(elevationOutput, -MAX_EL_VELOCITY, MAX_EL_VELOCITY);

  // Prüfen ob Zielposition erreicht
  float azError = abs(targetAzimuth - currentAzimuth);

  float elError = abs(targetElevation - currentElevation);

  //Serial.printf("Nordausrichtung - Az: %.2f° (Fehler: %.2f°), El: %.2f° (Fehler: %.2f°)\n",
  //              currentAzimuth, azError, currentElevation, elError);

  // Zielposition erreicht?
  if (azError < 0.75 && elError < 0.75) {
    setAzimuthVelocity(0);
    setElevationVelocity(0);
    gotoPositionactive = false;
    movementActive = false;
    speed_azimuth_last = 0.0;
    speed_elevation_last = 0.0;
    aufStartposition = true;
    sendValueTrackBLE("AT STARTPOSITION");
  }
}

void performRamp(uint32_t dt) {

  //Serial.printf("Delta: %d\n", dt);
  float dtf = (float)dt / 1000.0;
  float speed_diff_ele = speed_elevation - speed_elevation_last;
  float speed_diff_azi = speed_azimuth - speed_azimuth_last;

  float acc_ele = fabs(speed_diff_ele) / dtf;
  float acc_azi = fabs(speed_diff_azi) / dtf;

  if (acc_ele > ele_accel) {
    acc_ele = ele_accel;
  }

  if (acc_azi > azi_accel) {
    acc_azi = azi_accel;
  }

  if (speed_diff_ele > 0) {
    speed_ele_ramp_set = speed_elevation_last + (acc_ele * dtf);
  } else {
    speed_ele_ramp_set = speed_elevation_last + (acc_ele * -dtf);
  }

  if (speed_diff_azi > 0) {
    speed_azi_ramp_set = speed_azimuth_last + (acc_azi * dtf);
  } else {
    speed_azi_ramp_set = speed_azimuth_last + (acc_azi * -dtf);
  }

  if (motorenStoppen) {
    if (fabs(speed_azi_ramp_set) < 0.25) {
      speed_azi_ramp_set = 0.0;
    }
    if (fabs(speed_ele_ramp_set) < 0.25) {
      speed_ele_ramp_set = 0.0;
    }
    if (speed_ele_ramp_set == 0 && speed_azi_ramp_set == 0) {
      movementActive = false;
      motorenStoppen = false;
    }
  }

  setAzimuthVelocity(speed_azi_ramp_set);
  setElevationVelocity(speed_ele_ramp_set);

  speed_elevation_last = speed_ele_ramp_set;
  speed_azimuth_last = speed_azi_ramp_set;

  String msg = "AP: " + String(currentAzimuth) + " " + String(currentElevation);

  //Serial.printf("Speed Azi: %.2f, Speed Azi Ramp: %.2f, Speed Ele: %.2f, Speed Ele Ramp: %.2f\n", speed_azimuth, speed_azi_ramp_set, speed_elevation, speed_ele_ramp_set);
  sendValueTrackBLE(msg);
}

bool setBNOSensorActive() {
  if(IphoneIsSensor) {
    IphoneIsSensor = false;
    detachInterrupt(digitalPinToInterrupt(INDEX_HORI));
    detachInterrupt(digitalPinToInterrupt(INDEX_VERTI));
  }
  bool hat_geklappt = false;
  bool hat_geklappt1 = false;

  BNO085IsSensor = true;
  serialBN0.setRxBufferSize(1024);
  serialBN0.setTxBufferSize(1024);

  if (!bno08x.begin_UART(&serialBN0)) {  // Requires a device with > 300 byte UART buffer!
                                         //if (!bno08x.begin_SPI(BNO08X_CS, BNO08X_INT)) {
    if (deviceConnected) {
      sendStatusBLE("Konnte keinen BNO Sensor finden!");
      return false;
    }
  }

  hat_geklappt = setReports(reportType, reportIntervalUs);
  delay(50);
  hat_geklappt1 = setReports(reportType1, reportIntervalUs);
  delay(50);

  Serial.println("BNO085 ist jetzt Sensor!");

  return (hat_geklappt && hat_geklappt1);
}

void IRAM_ATTR horiCountUp() {
  if(azi_drehrichtung == -1) {
    indexCountHori--;
  } else if (azi_drehrichtung == 1) {
    indexCountHori++;
  }
}

void IRAM_ATTR vertiCountUp() {
  if(ele_drehrichtung == -1) {
    indexCountVerti--;
  } else if (ele_drehrichtung == 1) {
    indexCountVerti++;
  }
}

bool setIphoneSensorActive() {
  if(BNO085IsSensor) {
    BNO085IsSensor = false;
    bno08x.hardwareReset();
  }
  bool hat_geklappt = false;

  pinMode(INDEX_HORI, INPUT);
  pinMode(INDEX_VERTI, INPUT);

  attachInterrupt(digitalPinToInterrupt(INDEX_HORI), horiCountUp, RISING);
  attachInterrupt(digitalPinToInterrupt(INDEX_VERTI), vertiCountUp, RISING);

  hat_geklappt = true;

  Serial.println("IPhone ist jetzt Sensor");

  return hat_geklappt;
}

void computeIndexReadings() {
  float aziDegreesMoved = (float) indexCountHoriAuslesen * aziIndexConvFaktor;
  float eleDegreesMoved = (float) indexCountVertiAuslesen * eleIndexConvFaktor;

  //Serial.printf("Azi: Counts: %d, Degress: %.2f\n", indexCountHoriAuslesen, aziDegreesMoved);
  //Serial.printf("Ele: Counts: %d, Degress: %.2f\n", indexCountVertiAuslesen, eleDegreesMoved);

  currentAzimuth += aziDegreesMoved;
  if(currentAzimuth < 0.0) {
    float temp_diff = 360.0 - currentAzimuth;
    currentAzimuth = temp_diff;
  }
  currentElevation += eleDegreesMoved;

  //Serial.printf("Azi: %.2f°, Ele: %.2f\n", currentAzimuth, currentElevation);
}