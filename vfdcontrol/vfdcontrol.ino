// =============== HVAC CONTROLLER - DUAL RS485 VERSION ===============
#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <SoftwareSerial.h>
#include <ModbusMaster.h>
#include <PID_v1.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Bounce2.h>
#include <EEPROM.h>

// ===================== EEPROM CONFIG =====================
#define EEPROM_SIZE 32

struct EEPROMAddresses {
  uint16_t TEMP_SETPOINT = 0;
  uint16_t HUM_SETPOINT = 4;
  uint16_t VFD_FREQUENCY = 8;
  uint16_t HGB_ON_TIME = 12;
  uint16_t CHW_INLET_ADDR = 16;
  uint16_t CHW_OUTLET_ADDR = 24;
  uint16_t COIL_INLET_ADDR = 32;
  uint16_t COIL_OUTLET_ADDR = 40;
  uint16_t SENSOR_MAGIC = 48;
  uint16_t MAGIC_NUMBER = 50;
};

EEPROMAddresses eeAddr;
const uint16_t SENSOR_MAGIC_VALUE = 0xA5A5;
const uint16_t EEPROM_MAGIC = 0x55AA;

// ===== ULN2003 Stepper Control Pins =====
#define IN1_PIN  26 
#define IN2_PIN  27
#define IN3_PIN  28
#define IN4_PIN  29

// ===================== DISPLAY CONFIGURATION =====================
#define MAIN_SCREEN_1 0
#define MAIN_SCREEN_2 1
#define MAIN_SCREEN_3 2
#define MAIN_SCREEN_4 3
byte currentMainScreen = MAIN_SCREEN_1;
unsigned long lastScreenCycleTime = 0;
const unsigned long SCREEN_CYCLE_INTERVAL = 5000;

// Display trackers
static float lastShownTemp = -1000;
static float lastShownHum = -1000;
static float lastShownTempSP = -1000;
static float lastShownHumSP = -1000;
static float lastShownVFD = -1000;
static bool lastHGBState = false;
static bool lastAC1State = false;
static bool lastAC2State = false;
static bool lastOverrideState = false;
static bool lastSlaveErrorState = false;
static bool lastSensorErrorState = false;
static bool lastBlowerState = false;
static int lastCHWValvePos = -1;
static float lastCHWInletTemp = -1000;
static float lastCHWOutletTemp = -1000;
static float lastCHWDeltaT = -1000;

// ===== DS18B20 Chilled Water Sensor Configuration =====
#define ONE_WIRE_BUS_CHW 49
OneWire oneWire_CHW(ONE_WIRE_BUS_CHW);
DallasTemperature sensors_CHW(&oneWire_CHW);

DeviceAddress chwInletAddr, chwOutletAddr, coilInletAddr, coilOutletAddr;
int numberOfSensors = 0;
float chwDeltaT = 0.0;
long valvePosition = 0;
const long MAX_STEPS = 200;

// ===================== HARDWARE CONFIGURATION =====================
// XY-MD03 Temperature/Humidity Sensor
unsigned long lastXYMD03ReadTime = 0;
const unsigned long XY_MD03_READ_INTERVAL = 2000;
bool xyMd03SensorError = false;

const int velPin = A2, pressurePin = A3;
const int refrigerantTemp1Pin = A14, refrigerantTemp2Pin = A15;

// Current sensor pins
const int ac1CurrentPin = A8;
const int ac2CurrentPin = A9;
const int heaterRCurrentPin = A10;
const int heaterYCurrentPin = A11;
const int heaterBCurrentPin = A12;
const int motorCurrentPin = A13;

// Current thresholds
const float AC_CURRENT_MAX = 30.0;
const float HEATER_CURRENT_MAX = 40.0;
const float MOTOR_CURRENT_MAX = 40.0;

// Current calibration factors
const float AC_CURRENT_CALIBRATION = 30.0;
const float HEATER_CURRENT_CALIBRATION = 30.0;
const float MOTOR_CURRENT_CALIBRATION = 30.0;

// ----- Dual RS485 Communication -----
SoftwareSerial slaveRS485(10, 11);
const int slave_DE_RE = 2;

SoftwareSerial vfdRS485(8, 9);
const int vfd_DE_RE = 3;

ModbusMaster node;
const byte VFD_ADDRESS = 1;

// Communication monitoring
unsigned long lastSlaveResponseTime = 0;
const unsigned long SLAVE_TIMEOUT = 30000;
bool slaveCommunicationError = false;

// VFD Communication
unsigned long lastVFDUpdateTime = 0;
const unsigned long VFD_UPDATE_INTERVAL = 5000;
float vfdFrequency = 20.0;
bool vfdCommunicationError = false;
bool vfdRunning = false;

// ----- Actuators -----
const int damperPWMPin = 22;
const int chwValvePWMPin = 51;
const int hotGasServoPin = 50;
const int statusServoPin = 12;
const int tempControlServoPin = 13;

// ----- Relays (Active LOW) -----
const int ac1Pin = 32, ac2Pin = 33;
const int heaterRPin = 34, heaterYPin = 35, heaterBPin = 36;
const int blowerRelayPin = 37;
const int compressorPin = 52;

// ----- Safety Inputs -----
const int lowPressurePin = 23;
const int highPressurePin = 24;
const int fireSignalPin = 25;

// ----- LCD -----
LiquidCrystal_I2C lcd(0x27, 20, 4);

// ----- Buttons with Bounce2 -----
const int setButtonPin = 42, upButtonPin = 43, downButtonPin = 44, enterButtonPin = 45;
Bounce setButton = Bounce();
Bounce upButton = Bounce();
Bounce downButton = Bounce();
Bounce enterButton = Bounce();

// ===================== BUTTON STATE MACHINE =====================
enum ButtonState { 
  BUTTON_IDLE, 
  BUTTON_PRESSED, 
  BUTTON_HELD, 
  BUTTON_RELEASED 
};

struct ButtonHandler {
  ButtonState state = BUTTON_IDLE;
  unsigned long pressStartTime = 0;
  const unsigned long HOLD_THRESHOLD = 1000;
  bool rapidFireActive = false;
  unsigned long lastRapidFire = 0;
  const unsigned long RAPID_FIRE_INTERVAL = 200;
};

ButtonHandler setBtnHandler, upBtnHandler, downBtnHandler, enterBtnHandler;

// ===================== TIMING VARIABLES =====================
unsigned long lastLoopTime = 0;
const unsigned long LOOP_INTERVAL = 200;
unsigned long lastControlTime = 0;
unsigned long lastCommTime = 0;
unsigned long lastDisplayTime = 0;
unsigned long lastSafetyCheck = 0;

// ===================== CONTROL PARAMETERS =====================
double chwInput, chwOutput, chwSetpoint;
PID chwPID(&chwInput, &chwOutput, &chwSetpoint, 2.0, 0.5, 1.0, DIRECT);

float tempSetPoint = 22.0, humSetPoint = 55.0;
bool useSetpointOffsets = true;
bool enableLTDMS = true;
bool useMasterOverride = false;

unsigned long compressorRestartDelayMs = 10000;
unsigned long hgbOnMs = 30000;
unsigned long hgbRelockMs = 15000;

int damperMinPWM = 25;
int damperMaxPWMManual = 128;
float ltdmsStart = -1.0, ltdmsStop = -6.0;

// ===================== SYSTEM STATE =====================
struct {
  // Sensor readings
  float temperature = 0, humidity = 0;
  float velocity = 0, pressure = 0;
  float chwInletTemp = 0, chwOutletTemp = 0;
  bool fumigationMode = false;
  
  // Current sensor readings
  float ac1Current = 0;
  float ac2Current = 0;
  float heaterRCurrent = 0;
  float heaterYCurrent = 0;
  float heaterBCurrent = 0;
  float motorCurrent = 0;
  
  // Equipment states
  bool ac1State = false, ac2State = false;
  unsigned long ac1OffTime = 0, ac2OffTime = 0;
  bool blowerRunning = false;
  bool hgbActive = false;
  unsigned long hgbStartTime = 0;
  unsigned long hgbLockoutUntil = 0;
  
  // Safety
  bool pressureAlarm = false, fireAlarm = false;
  bool compressorFault = false, motorFault = false;

  // Modes
  bool nightMode = false;
  bool nightModeInitialized = false;
  bool chwValveAuto = true;
  float chwValvePos = 0;
  
  // Fumigation mode
  unsigned long fumigationStartTime;
  unsigned long fumigationDuration;
  unsigned long fumigationRemaining;
  
  // RS485 communication
  float tempSP = 22.0;
  float humSP = 55.0;
  int nightModeSlave = 0;
  bool vfdFrequencyManuallySet = false;
  unsigned long lastManualFrequencySet = 0;
  bool ac1Fault = false;
  bool ac2Fault = false;
  unsigned long ac1FaultTime = 0;
  unsigned long ac2FaultTime = 0;
  const unsigned long COMPRESSOR_FAULT_RESET_TIME = 30000;

} sys;

// ===================== MENU SYSTEM =====================
enum MenuState { MAIN_SCREEN, SET_TEMP, SET_HUM, SET_FREQ, SET_HGB, SET_OVERRIDE };
MenuState currentMenu = MAIN_SCREEN;

// ===================== INTERRUPT DRIVEN BUTTON HANDLING =====================
volatile bool setButtonPressed = false;
volatile bool upButtonPressed = false;
volatile bool downButtonPressed = false;
volatile bool enterButtonPressed = false;

volatile bool setButtonReleased = false;
volatile bool upButtonReleased = false;
volatile bool downButtonReleased = false;
volatile bool enterButtonReleased = false;

ISR(TIMER2_COMPA_vect) {
    setButton.update();
    upButton.update();
    downButton.update();
    enterButton.update();

    if (setButton.fell()) setButtonPressed = true;
    if (upButton.fell()) upButtonPressed = true;
    if (downButton.fell()) downButtonPressed = true;
    if (enterButton.fell()) enterButtonPressed = true;
    
    if (setButton.rose()) setButtonReleased = true;
    if (upButton.rose()) upButtonReleased = true;
    if (downButton.rose()) downButtonReleased = true;
    if (enterButton.rose()) enterButtonReleased = true;
}

// ===================== CORE FUNCTIONS =====================
void setup() {
  // ULN2003 setup
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);
  
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, LOW);
  digitalWrite(IN4_PIN, LOW);

  initHardware();
  initEEPROM();
  
  setVFDFrequency(vfdFrequency);
  startVFD();
  blowerOn();
  
  findDS18B20Sensors();
  
  chwPID.SetMode(AUTOMATIC);
  
  lastSlaveResponseTime = millis();
   
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(2, 1);
  lcd.print("HVAC Controller");
  lcd.setCursor(4, 2);
  lcd.print("Initializing...");
  delay(2000);
  
  resetDisplayTrackers();
  lcd.clear();

  // Configure Timer2 for 10ms interrupts
  noInterrupts();
  TCCR2A = 0;
  TCCR2B = 0;
  OCR2A = 155;
  TCCR2A |= (1 << WGM21);
  TCCR2B |= (1 << CS22) | (1 << CS21) | (1 << CS20);
  TIMSK2 |= (1 << OCIE2A);
  interrupts();
 
  delay(1000);
}

void loop() {
  static unsigned long lastDebugPrint = 0;
  unsigned long currentMillis = millis();
  
  if (currentMillis - lastDebugPrint > 5000) {
    Serial.print("System running, millis: ");
    Serial.println(currentMillis);
    lastDebugPrint = currentMillis;
  }
  
  processButtonFlags(currentMillis);
  
  if (sys.fumigationMode) {
    handleFumigationMode();
  } else {
    if (currentMillis - lastControlTime >= 200) {
      lastControlTime = currentMillis;
      readSensors();
      readCHWTempsDS18B20();
      handleNormalMode();
    }
  }
  
  if (currentMillis - lastCommTime >= 3000) {
    lastCommTime = currentMillis;
    handleSlaveCommunication();
  }
  
  if (currentMillis - lastDisplayTime >= 500) {
    lastDisplayTime = currentMillis;
    updateDisplay();
  }
  
  checkVFDStatus();
  checkSerialCommands();
  debugSetpointChanges();
  checkManualFrequencyTimeout();
  
  unsigned long loopTime = millis() - lastLoopTime;
  if (loopTime > 100) {
    Serial.print("Loop time: ");
    Serial.print(loopTime);
    Serial.println("ms - TOO LONG!");
  }
  lastLoopTime = millis();
}

// ===================== VFD FUNCTIONS =====================
void setVFDFrequency(float hz) {
    hz = constrain(hz, 20.0, 50.0);
    uint16_t valueToSend = (uint16_t)(hz * 100);
    
    digitalWrite(vfd_DE_RE, HIGH);
    delayMicroseconds(100);
    
    node.writeSingleRegister(0x2001, valueToSend);
    
    digitalWrite(vfd_DE_RE, LOW);
    
    Serial.print("Frequency set: ");
    Serial.print(hz);
    Serial.println(" Hz");
    vfdFrequency = hz;
}

void startVFD() {
    digitalWrite(vfd_DE_RE, HIGH);
    delayMicroseconds(100);
    
    node.writeSingleRegister(0x2000, 0x0001);
    
    digitalWrite(vfd_DE_RE, LOW);

    Serial.println("VFD Start Command Sent");
    vfdRunning = true;
    sys.blowerRunning = true;
}

void stopVFD() {
    digitalWrite(vfd_DE_RE, HIGH);
    delayMicroseconds(100);
    
    node.writeSingleRegister(0x2000, 0x0005);
    
    digitalWrite(vfd_DE_RE, LOW);
    
    Serial.println("VFD Stopped");
    vfdRunning = false;
    sys.blowerRunning = false;
}

void resetVFD() {
    digitalWrite(vfd_DE_RE, HIGH);
    delayMicroseconds(100);
    
    node.writeSingleRegister(0x2000, 0x0007);
    
    digitalWrite(vfd_DE_RE, LOW);
    
    Serial.println("VFD Reset Command Sent");
}

// SIMPLE VFD STATUS CHECK
void checkVFDStatus() {
    static unsigned long lastCheck = 0;
    if (millis() - lastCheck < 5000) return; // Check every 5 seconds
    lastCheck = millis();
    
    digitalWrite(vfd_DE_RE, HIGH);
    delayMicroseconds(100);
    
    uint8_t result = node.readHoldingRegisters(0x2100, 3);
    
    digitalWrite(vfd_DE_RE, LOW);

    if (result == node.ku8MBSuccess) {
        uint16_t runStatus = node.getResponseBuffer(0);
        uint16_t faultCode = node.getResponseBuffer(2);
        
        // Check if VFD is running
        vfdRunning = (runStatus == 0x0001); // 0001H = slave run
        sys.blowerRunning = vfdRunning;
        
        // Check for faults
        if (faultCode != 0x0000) {
            Serial.print("VFD Fault: 0x");
            Serial.println(faultCode, HEX);
            vfdCommunicationError = true;
            
            // Stop system on fault
            emergencyShutdown();
        } else {
            vfdCommunicationError = false;
        }
        
        Serial.print("VFD Status: ");
        Serial.print(vfdRunning ? "RUNNING" : "STOPPED");
        Serial.print(", Fault: ");
        Serial.println(faultCode == 0x0000 ? "NONE" : "YES");
        
    } else {
        Serial.println("VFD Status Read Failed!");
        vfdCommunicationError = true;
    }
}

void handleVFDfault(uint16_t faultCode) {
    Serial.print("VFD Fault: 0x");
    Serial.println(faultCode, HEX);
    
    switch (faultCode) {
        case 0x0001: Serial.println("Overcurrent fault"); break;
        case 0x0002: Serial.println("Overvoltage fault"); break;
        case 0x0003: Serial.println("Undervoltage fault"); break;
        case 0x0004: Serial.println("Inverter overload"); break;
        case 0x0005: Serial.println("Motor overload"); break;
        case 0x0006: Serial.println("Input phase loss"); break;
        case 0x0007: Serial.println("Output phase loss"); break;
        case 0x0008: Serial.println("Overheat fault"); break;
        default: Serial.println("Unknown fault"); break;
    }
    
    sys.motorFault = true;
    emergencyShutdown();
}

// ===================== BUTTON FUNCTIONS =====================
void processButtonState(ButtonHandler &handler, void (*actionCallback)(bool isHold, bool isRapidFire), unsigned long currentMillis) {
    switch(handler.state) {
        case BUTTON_IDLE:
            handler.state = BUTTON_PRESSED;
            handler.pressStartTime = currentMillis;
            actionCallback(false, false);
            break;

        case BUTTON_PRESSED:
            if (currentMillis - handler.pressStartTime > handler.HOLD_THRESHOLD) {
                handler.state = BUTTON_HELD;
                handler.rapidFireActive = true;
                handler.lastRapidFire = currentMillis;
                actionCallback(true, false);
            }
            break;

        case BUTTON_HELD:
            if (handler.rapidFireActive && (currentMillis - handler.lastRapidFire > handler.RAPID_FIRE_INTERVAL)) {
                handler.lastRapidFire = currentMillis;
                actionCallback(true, true);
            }
            break;

        case BUTTON_RELEASED:
            handler.state = BUTTON_IDLE;
            handler.rapidFireActive = false;
            break;
    }
}

void processButtonFlags(unsigned long currentMillis) {
  if (setButtonPressed) {
    setButtonPressed = false;
    processButtonState(setBtnHandler, handleSetButtonAction, currentMillis);
  }
  if (setButtonReleased) {
    setButtonReleased = false;
    resetButtonState(setBtnHandler);
  }

  if (upButtonPressed) {
    upButtonPressed = false;
    processButtonState(upBtnHandler, handleUpButtonAction, currentMillis);
  }
  if (upButtonReleased) {
    upButtonReleased = false;
    resetButtonState(upBtnHandler);
  }

  if (downButtonPressed) {
    downButtonPressed = false;
    processButtonState(downBtnHandler, handleDownButtonAction, currentMillis);
  }
  if (downButtonReleased) {
    downButtonReleased = false;
    resetButtonState(downBtnHandler);
  }

  if (enterButtonPressed) {
    enterButtonPressed = false;
    processButtonState(enterBtnHandler, handleEnterButtonAction, currentMillis);
  }
  if (enterButtonReleased) {
    enterButtonReleased = false;
    resetButtonState(enterBtnHandler);
  }
}

void resetButtonState(ButtonHandler &handler) {
  handler.state = BUTTON_IDLE;
  handler.rapidFireActive = false;
  handler.pressStartTime = 0;
  handler.lastRapidFire = 0;
}

void handleUpButtonAction(bool isHold, bool isRapidFire) {
  if (isHold && isRapidFire) {
    adjustSetting(5);
    updateDisplay();
  } else {
    adjustSetting(1);
    updateDisplay();
  }
}

void handleDownButtonAction(bool isHold, bool isRapidFire) {
  if (isHold && isRapidFire) {
    adjustSetting(-5);
    updateDisplay();
  } else {
    adjustSetting(-1);
    updateDisplay();
  }
}

void handleSetButtonAction(bool isHold, bool isRapidFire) {
  if (!isHold) {
    handleSetButton();
    updateDisplay();
  }
}

void handleEnterButtonAction(bool isHold, bool isRapidFire) {
  if (!isHold) {
    if (currentMenu == MAIN_SCREEN) {
      currentMainScreen = (currentMainScreen + 1) % 4;
      lcd.clear();
      lastScreenCycleTime = millis();
      resetDisplayTrackers();
    } else {
      currentMenu = MAIN_SCREEN;
      lcd.clear();
      resetDisplayTrackers();
    }
    updateDisplay();
  }
}

void handleSetButton() {
  switch(currentMenu) {
    case MAIN_SCREEN: currentMenu = SET_TEMP; lcd.clear(); break;
    case SET_TEMP:    currentMenu = SET_HUM; lcd.clear(); break;
    case SET_HUM:     currentMenu = SET_FREQ; lcd.clear(); break;
    case SET_FREQ:    currentMenu = SET_HGB; lcd.clear(); break;
    case SET_HGB:     currentMenu = SET_OVERRIDE; lcd.clear(); break;
    case SET_OVERRIDE: currentMenu = MAIN_SCREEN; lcd.clear(); break;
  }
}

void adjustSetting(int direction) {
  switch(currentMenu) {
    case SET_TEMP:
      tempSetPoint = constrain(tempSetPoint + (0.1 * direction), 18.0, 30.0);
      EEPROM.put(eeAddr.TEMP_SETPOINT, tempSetPoint);
      Serial.print("Temp SP saved: "); Serial.println(tempSetPoint);
      break;
      
    case SET_HUM:
      humSetPoint = constrain(humSetPoint + direction, 30, 80);
      EEPROM.put(eeAddr.HUM_SETPOINT, humSetPoint);
      Serial.print("Hum SP saved: "); Serial.println(humSetPoint);
      break;
      
    case SET_FREQ:
      vfdFrequency = constrain(vfdFrequency + direction, 20, 50);
      EEPROM.put(eeAddr.VFD_FREQUENCY, vfdFrequency);
      Serial.print("VFD Freq saved: "); Serial.println(vfdFrequency);
      
      sys.vfdFrequencyManuallySet = true;
      sys.lastManualFrequencySet = millis();
      setVFDFrequency(vfdFrequency);
      break;
      
    case SET_HGB:
      hgbOnMs = constrain(hgbOnMs + (5000 * direction), 10000, 180000);
      EEPROM.put(eeAddr.HGB_ON_TIME, hgbOnMs);
      Serial.print("HGB Time saved: "); Serial.println(hgbOnMs);
      break;
      
    case SET_OVERRIDE:
      useMasterOverride = !useMasterOverride;
      break;
  }
}

// ===================== DISPLAY FUNCTIONS =====================
void updateDisplay() {
  static unsigned long lastUpdate = 0;
  unsigned long currentMillis = millis();
  
  if (currentMenu == MAIN_SCREEN && currentMillis - lastUpdate < 500) {
    return;
  }
  lastUpdate = currentMillis;

  if (currentMenu == MAIN_SCREEN && millis() - lastScreenCycleTime > SCREEN_CYCLE_INTERVAL) {
    currentMainScreen = (currentMainScreen + 1) % 4;
    lcd.clear();
    lastScreenCycleTime = millis();
    resetDisplayTrackers();
  }

  switch(currentMenu) {
    case MAIN_SCREEN: updateMainScreen(); break;
    case SET_TEMP: updateSetTempScreen(); break;
    case SET_HUM: updateSetHumScreen(); break;
    case SET_FREQ: updateSetFreqScreen(); break;
    case SET_HGB: updateSetHGBScreen(); break;
    case SET_OVERRIDE: updateSetOverrideScreen(); break;
    default: lcd.clear(); lcd.print("Invalid Menu"); break;
  }
}

void updateMainScreen() {
  switch(currentMainScreen) {
    case MAIN_SCREEN_1: updateScreen1(); break;
    case MAIN_SCREEN_2: updateScreen2(); break;
    case MAIN_SCREEN_3: updateScreen3(); break;
    case MAIN_SCREEN_4: updateScreen4(); break;
  }
}

void updateScreen1() {
  lcd.setCursor(0, 0);
  lcd.print(" ENVIRONMENTAL DATA ");
  
  lcd.setCursor(0, 1);
  lcd.print("T:");
  lcd.setCursor(2, 1);
  if (xyMd03SensorError || isnan(sys.temperature)) {
    lcd.print("ERR      ");
  } else {
    if (sys.temperature < 10) lcd.print(" ");
    lcd.print(sys.temperature, 1);
    lcd.print("C  ");
  }

  lcd.setCursor(10, 1);
  lcd.print("H:");
  lcd.setCursor(12, 1);
  if (xyMd03SensorError || isnan(sys.humidity)) {
    lcd.print("ERR   ");
  } else {
    if (sys.humidity < 10) lcd.print(" ");
    lcd.print(sys.humidity, 0);
    lcd.print("%  ");
  }

  lcd.setCursor(0, 2);
  lcd.print("SP:");
  float currentTempSP = useMasterOverride ? tempSetPoint : sys.tempSP;
  lcd.setCursor(3, 2);
  lcd.print(currentTempSP, 1);
  lcd.print("C  ");

  lcd.setCursor(10, 2);
  lcd.print("HSP:");
  float currentHumSP = useMasterOverride ? humSetPoint : sys.humSP;
  lcd.setCursor(14, 2);
  lcd.print(currentHumSP, 0);
  lcd.print("%  ");

  lcd.setCursor(0, 3);
  lcd.print(useMasterOverride ? "MASTER" : "SLAVE ");
  lcd.setCursor(6, 3);
  lcd.print(slaveCommunicationError ? "*COM ERR" : "COM OK ");
  
  lcd.setCursor(14, 3);
  if (sys.fumigationMode) {
    unsigned long minutes = getFumigationRemainingMinutes();
    unsigned long seconds = getFumigationRemainingSeconds();
    lcd.print("F:");
    if (minutes < 10) lcd.print("0");
    lcd.print(minutes);
    lcd.print(":");
    if (seconds < 10) lcd.print("0");
    lcd.print(seconds);
  } else {
    lcd.print(sys.nightModeSlave ? "NIGHT" : "     ");
  }
}

void updateScreen2() {
  lcd.setCursor(0, 0);
  lcd.print("   SYSTEM STATUS   ");
  
  lcd.setCursor(0, 1);
  lcd.print("VFD:");
  lcd.setCursor(4, 1);
  if (vfdFrequency < 10) lcd.print(" ");
  lcd.print(vfdFrequency, 0);
  lcd.print("Hz ");

  lcd.setCursor(10, 1);
  lcd.print("BLW:");
  lcd.setCursor(14, 1);
  lcd.print(sys.blowerRunning ? "ON " : "OFF");

  lcd.setCursor(0, 2);
  lcd.print("AC1:");
  lcd.setCursor(4, 2);
  lcd.print(sys.ac1State ? "ON " : "OFF");

  lcd.setCursor(10, 2);
  lcd.print("AC2:");
  lcd.setCursor(14, 2);
  lcd.print(sys.ac2State ? "ON " : "OFF");

  lcd.setCursor(0, 3);
  lcd.print("HGB:");
  lcd.setCursor(4, 3);
  lcd.print(sys.hgbActive ? "ACTIVE " : "INACTIVE");

  lcd.setCursor(12, 3);
  lcd.print("ERR:");
  lcd.setCursor(16, 3);
  lcd.print(vfdCommunicationError ? "YES" : "NO ");
}

void updateScreen3() {
  lcd.setCursor(0, 0);
  lcd.print("  CURRENT MONITOR  ");
  
  lcd.setCursor(0, 1);
  lcd.print("AC1:");
  lcd.print(sys.ac1Current, 1);
  lcd.print("A ");
  
  lcd.setCursor(10, 1);
  lcd.print("AC2:");
  lcd.print(sys.ac2Current, 1);
  lcd.print("A ");

  lcd.setCursor(0, 2);
  lcd.print("HR:");
  lcd.print(sys.heaterRCurrent, 1);
  lcd.print("A ");
  
  lcd.setCursor(7, 2);
  lcd.print("HY:");
  lcd.print(sys.heaterYCurrent, 1);
  lcd.print("A ");
  
  lcd.setCursor(14, 2);
  lcd.print("HB:");
  lcd.print(sys.heaterBCurrent, 1);
  lcd.print("A");

  lcd.setCursor(0, 3);
  lcd.print("MOT:");
  lcd.print(sys.motorCurrent, 1);
  lcd.print("A ");
  
  lcd.setCursor(10, 3);
  if (sys.fumigationMode) {
    unsigned long minutes = getFumigationRemainingMinutes();
    unsigned long seconds = getFumigationRemainingSeconds();
    lcd.print("F:");
    if (minutes < 10) lcd.print("0");
    lcd.print(minutes);
    lcd.print(":");
    if (seconds < 10) lcd.print("0");
    lcd.print(seconds);
  } else {
    lcd.print("CHW:");
    lcd.print(sys.chwValvePos, 0);
    lcd.print("% ");
  }
}

void updateScreen4() {
  lcd.setCursor(0, 0);
  lcd.print("  CHW SYSTEM STATUS ");
  
  lcd.setCursor(0, 1);
  lcd.print("IN:");
  lcd.setCursor(3, 1);
  if (sys.chwInletTemp == -127.0) {
    lcd.print("ERR    ");
  } else {
    lcd.print(sys.chwInletTemp, 1);
    lcd.print("C   ");
  }

  lcd.setCursor(10, 1);
  lcd.print("OUT:");
  lcd.setCursor(14, 1);
  if (sys.chwOutletTemp == -127.0) {
    lcd.print("ERR    ");
  } else {
    lcd.print(sys.chwOutletTemp, 1);
    lcd.print("C   ");
  }

  lcd.setCursor(0, 2);
  lcd.print("DELTA-T:");
  lcd.setCursor(8, 2);
  if (sys.chwInletTemp == -127.0 || sys.chwOutletTemp == -127.0) {
    lcd.print("ERR    ");
  } else {
    lcd.print(chwDeltaT, 1);
    lcd.print("C    ");
  }

  lcd.setCursor(15, 2);
  lcd.print("V:");
  lcd.print(sys.chwValvePos, 0);
  lcd.print("%");

  lcd.setCursor(0, 3);
  if (sys.fumigationMode) {
    unsigned long minutes = getFumigationRemainingMinutes();
    unsigned long seconds = getFumigationRemainingSeconds();
    lcd.print("FUMIGATION: ");
    if (minutes < 10) lcd.print("0");
    lcd.print(minutes);
    lcd.print(":");
    if (seconds < 10) lcd.print("0");
    lcd.print(seconds);
  } else {
    lcd.print("MODE:");
    lcd.print(useMasterOverride ? "MASTER " : "SLAVE  ");
    lcd.print(sys.nightModeSlave ? "NIGHT" : "DAY  ");
  }
}

void updateSetTempScreen() {
  lcd.clear();
  lcd.setCursor(3, 0);
  lcd.print("SET TEMPERATURE");
  lcd.setCursor(0, 2);
  lcd.print("Current: ");
  lcd.print(sys.temperature, 1);
  lcd.print("C");
  lcd.setCursor(0, 3);
  lcd.print("Setpoint: ");
  lcd.print(tempSetPoint, 1);
  lcd.print("C");
}

void updateSetHumScreen() {
  lcd.clear();
  lcd.setCursor(5, 0);
  lcd.print("SET HUMIDITY");
  lcd.setCursor(0, 2);
  lcd.print("Current: ");
  lcd.print(sys.humidity, 0);
  lcd.print("%");
  lcd.setCursor(0, 3);
  lcd.print("Setpoint: ");
  lcd.print(humSetPoint, 0);
  lcd.print("%");
}

void updateSetFreqScreen() {
  lcd.clear();
  lcd.setCursor(4, 0);
  lcd.print("SET VFD FREQUENCY");
  lcd.setCursor(0, 2);
  lcd.print("Current Frequency:");
  lcd.setCursor(4, 3);
  lcd.print(vfdFrequency, 0);
  lcd.print(" Hz");
}

void updateSetHGBScreen() {
  lcd.clear();
  lcd.setCursor(4, 0);
  lcd.print("SET HGB TIME");
  lcd.setCursor(0, 2);
  lcd.print("Current Duration:");
  lcd.setCursor(4, 3);
  lcd.print(hgbOnMs / 1000);
  lcd.print(" seconds");
}

void updateSetOverrideScreen() {
  lcd.clear();
  lcd.setCursor(2, 0);
  lcd.print("MASTER OVERRIDE");
  lcd.setCursor(0, 2);
  lcd.print("Status: ");
  lcd.print(useMasterOverride ? "ENABLED" : "DISABLED");
  lcd.setCursor(0, 3);
  lcd.print("Comm: ");
  lcd.print(slaveCommunicationError ? "ERROR" : "OK");
}

void resetDisplayTrackers() {
  lastShownTemp = -1000;
  lastShownHum = -1000;
  lastShownTempSP = -1000;
  lastShownHumSP = -1000;
  lastShownVFD = -1000;
  lastHGBState = false;
  lastAC1State = false;
  lastAC2State = false;
  lastOverrideState = false;
  lastSlaveErrorState = false;
  lastSensorErrorState = false;
  lastBlowerState = false;
  lastCHWValvePos = -1;
  lastCHWInletTemp = -1000;
  lastCHWOutletTemp = -1000;
  lastCHWDeltaT = -1000;
}

// ===================== CONTROL FUNCTIONS =====================
void handleNightMode() {
  if (!sys.nightModeInitialized) {
    setVFDFrequency(30.0);
    sys.nightModeInitialized = true;
  }
  
  digitalWrite(ac1Pin, HIGH);
  digitalWrite(ac2Pin, HIGH);
  digitalWrite(heaterRPin, HIGH);
  digitalWrite(heaterYPin, HIGH);
  digitalWrite(heaterBPin, HIGH);
  
  controlCHWValve();
}

void handleNormalMode() {
  if (sys.nightModeInitialized) {
    setVFDFrequency(20.0);
    sys.nightModeInitialized = false;
  }
  
  controlBlower();
  controlACUnits();
  controlHumidity();
  controlHGB();
  controlCHWValve();
}

void controlBlower() {
  if (!sys.blowerRunning) {
    digitalWrite(blowerRelayPin, LOW);
    delay(100);
    startVFD();
  }
}

void blowerOn() {
  digitalWrite(blowerRelayPin, LOW);
  sys.blowerRunning = true;
  startVFD();
  Serial.println("Blower started");
}

void blowerOff() {
  stopVFD();
  digitalWrite(blowerRelayPin, HIGH);
  sys.blowerRunning = false;
  Serial.println("Blower stopped");
}

void controlACUnits() {
  if (slaveCommunicationError || useMasterOverride) {
    float effectiveTempSP = tempSetPoint;
    float tsp = useSetpointOffsets ? effectiveTempSP - 1.0 : effectiveTempSP;
    
    bool ac1CanStart = (millis() - sys.ac1OffTime) > compressorRestartDelayMs && !sys.ac1Fault;
    bool ac2CanStart = (millis() - sys.ac2OffTime) > compressorRestartDelayMs && !sys.ac2Fault;

    if (!sys.ac1Fault) {
      if (sys.temperature >= tsp + 0.6 && ac1CanStart) sys.ac1State = true;
      else if (sys.temperature <= tsp + 0.3) {
        sys.ac1State = false; 
        sys.ac1OffTime = millis();
      }
    }

    if (!sys.ac2Fault) {
      if (sys.temperature >= tsp + 0.9 && ac2CanStart) sys.ac2State = true;
      else if (sys.temperature <= tsp + 0.6) {
        sys.ac2State = false; 
        sys.ac2OffTime = millis();
      }
    }

    digitalWrite(ac1Pin, !sys.ac1State);
    digitalWrite(ac2Pin, !sys.ac2State);
    return;
  }
  
  float effectiveTempSP = sys.tempSP;
  float tsp = useSetpointOffsets ? effectiveTempSP - 1.0 : effectiveTempSP;
  
  bool ac1CanStart = (millis() - sys.ac1OffTime) > compressorRestartDelayMs && !sys.ac1Fault;
  bool ac2CanStart = (millis() - sys.ac2OffTime) > compressorRestartDelayMs && !sys.ac2Fault;

  if (!sys.ac1Fault) {
    if (sys.temperature > tsp + 0.6 && ac1CanStart) sys.ac1State = true;
    else if (sys.temperature <= tsp + 0.3) {
      sys.ac1State = false; 
      sys.ac1OffTime = millis();
    }
  }

  if (!sys.ac2Fault) {
    if (sys.temperature > tsp + 0.9 && ac2CanStart) sys.ac2State = true;
    else if (sys.temperature <= tsp + 0.6) {
      sys.ac2State = false; 
      sys.ac2OffTime = millis();
    }
  }

  digitalWrite(ac1Pin, !sys.ac1State);
  digitalWrite(ac2Pin, !sys.ac2State);
}

void controlHGB() {
  float effectiveTempSP = slaveCommunicationError ? tempSetPoint :
                         (useMasterOverride ? tempSetPoint : sys.tempSP);
  float tsp = useSetpointOffsets ? effectiveTempSP - 1.0 : effectiveTempSP;

  bool anyACRunning = sys.ac1State || sys.ac2State;
  
  if (anyACRunning && millis() >= sys.hgbLockoutUntil && !sys.hgbActive &&
      sys.temperature <= tsp + 0.3 && !sys.pressureAlarm) {
    eevOpen(50);
    sys.hgbActive = true;
    sys.hgbStartTime = millis();
  }

  if (sys.hgbActive && ((millis() - sys.hgbStartTime >= hgbOnMs) ||
                         sys.temperature >= tsp + 0.6 || !anyACRunning || sys.pressureAlarm)) {
    eevClose(50);
    sys.hgbActive = false;
    sys.hgbLockoutUntil = millis() + hgbRelockMs;
  }
}

void controlHumidity() {
  float effectiveHumSP = slaveCommunicationError ? humSetPoint : (useMasterOverride ? humSetPoint : sys.humSP);
  float effectiveTempSP = slaveCommunicationError ? tempSetPoint : (useMasterOverride ? tempSetPoint : sys.tempSP);
  
  float rsp = useSetpointOffsets ? effectiveHumSP - 5.0 : effectiveHumSP;
  float tsp = useSetpointOffsets ? effectiveTempSP - 1.0 : effectiveTempSP;

  int ltdmsMaxPWM = damperMaxPWMManual;
  if (enableLTDMS) {
    float rt1 = readRefTempC(refrigerantTemp1Pin);
    float rt2 = readRefTempC(refrigerantTemp2Pin);
    float coldest = min(rt1, rt2);

    if (coldest < ltdmsStart) {
      float frac = constrain((coldest - ltdmsStop) / (ltdmsStart - ltdmsStop), 0.0, 1.0);
      ltdmsMaxPWM = damperMinPWM + round(frac * (damperMaxPWMManual - damperMinPWM));
    }
  }

  bool forceMin = (sys.temperature >= tsp + 2.0) || (sys.humidity <= rsp + 3.0);
  int minPWM = damperMinPWM;
  int maxPWM = constrain(ltdmsMaxPWM, minPWM, 255);

  int pwmValue = forceMin ? minPWM : 
    constrain(map(sys.humidity*10, (rsp+3)*10, (rsp+10)*10, minPWM, maxPWM), minPWM, maxPWM);
  
  analogWrite(damperPWMPin, pwmValue);

  bool acOn = sys.ac1State || sys.ac2State;
  
  if (!acOn || sys.temperature >= tsp + 2.0) {
    digitalWrite(heaterRPin, HIGH);
    digitalWrite(heaterYPin, HIGH);
    digitalWrite(heaterBPin, HIGH);
    return;
  }

  if (sys.humidity >= rsp + 3.0) {
    digitalWrite(heaterRPin, LOW);
  } else if (sys.humidity <= rsp + 0.0) {
    digitalWrite(heaterRPin, HIGH);
  }

  if (sys.humidity >= rsp + 6.0) {
    digitalWrite(heaterYPin, LOW);
  } else if (sys.humidity <= rsp + 3.0) {
    digitalWrite(heaterYPin, HIGH);
  }

  if (sys.humidity >= rsp + 9.0) {
    digitalWrite(heaterBPin, LOW);
  } else if (sys.humidity <= rsp + 6.0) {
    digitalWrite(heaterBPin, HIGH);
  }
}

void controlCHWValve() {
  readCHWTempsDS18B20();
  
  if (!sys.chwValveAuto) {
    analogWrite(chwValvePWMPin, map(sys.chwValvePos, 0, 100, 0, 255));
    return;
  }

  int acCount = sys.ac1State + sys.ac2State;
  
  if (acCount <= 1) {
    sys.chwValvePos = 0;
  } 
  else {
    float effectiveTempSP = slaveCommunicationError ? tempSetPoint : (useMasterOverride ? tempSetPoint : sys.tempSP);
    float tsp = useSetpointOffsets ? effectiveTempSP - 1.0 : effectiveTempSP;
    
    if (sys.temperature >= tsp + 2.0) {
      sys.chwValvePos = 100;
    } 
    else {
      chwInput = sys.temperature;
      chwSetpoint = tsp;
      chwPID.Compute();
      sys.chwValvePos = constrain(chwOutput, 0, 100);
    }
  }
  
  analogWrite(chwValvePWMPin, map(sys.chwValvePos, 0, 100, 0, 255));
}

// ===================== SENSOR FUNCTIONS =====================
float readRefTempC(int pin) {
  int actualPin;
  if (pin == refrigerantTemp1Pin) actualPin = A14;
  else if (pin == refrigerantTemp2Pin) actualPin = A15;
  else actualPin = pin;
  
  int adc = analogRead(actualPin);
  return map(adc, 0, 1023, 50, -100) / 10.0;
}

void readSensors() {
  sys.velocity = map(analogRead(velPin), 0, 1023, 0, 100);
  sys.pressure = map(analogRead(pressurePin), 0, 1023, 0, 100);
  
  readAllCurrents();
  
  if (slaveCommunicationError && millis() - lastXYMD03ReadTime >= XY_MD03_READ_INTERVAL) {
    lastXYMD03ReadTime = millis();
    if (!readXYMD03Sensor()) {
      Serial.println("XY-MD03 sensor read failed");
    }
  }
  
  if (isnan(sys.temperature)) sys.temperature = -127;
  if (isnan(sys.humidity)) sys.humidity = -127;
  
  readCHWTempsDS18B20();
}

bool readXYMD03Sensor() {
  String response = "";

  digitalWrite(slave_DE_RE, HIGH);
  slaveRS485.print("READ\r\n");
  delay(10);
  digitalWrite(slave_DE_RE, LOW);

  delay(200);

  while (slaveRS485.available()) {
    char c = slaveRS485.read();
    response += c;
  }

  if (response.length() > 0) {
    Serial.print("Raw Response: ");
    Serial.println(response);

    int commaIndex = response.indexOf(',');
    if (commaIndex > 0) {
      String tempStr = response.substring(0, commaIndex);
      String humStr  = response.substring(commaIndex + 1);

      tempStr.replace("℃", "");
      humStr.replace("%", "");

      sys.temperature = tempStr.toFloat();
      sys.humidity    = humStr.toFloat();

      xyMd03SensorError = false;

      Serial.print("XY-MD03: T=");
      Serial.print(sys.temperature);
      Serial.print(" °C, H=");
      Serial.print(sys.humidity);
      Serial.println(" %");

      return true;
    }
  }

  xyMd03SensorError = true;
  Serial.println("XY-MD03: Invalid/No response");
  return false;
}

void checkSafety() {
  sys.pressureAlarm = !digitalRead(lowPressurePin) || !digitalRead(highPressurePin);
  sys.fireAlarm = !digitalRead(fireSignalPin);
}

void emergencyShutdown() {
  blowerOff();
  sys.ac1State = false;
  sys.ac2State = false;
  
  digitalWrite(ac1Pin, HIGH);
  digitalWrite(ac2Pin, HIGH);
  digitalWrite(heaterRPin, HIGH);
  digitalWrite(heaterYPin, HIGH);
  digitalWrite(heaterBPin, HIGH);
  
  stopVFD();

  static unsigned long lastDisplay = 0;
  unsigned long currentMillis = millis();
  if (currentMillis - lastDisplay > 1000) {
    lcd.clear();
    lcd.setCursor(2, 1);
    lcd.print("EMERGENCY SHUTDOWN");
    lcd.setCursor(2, 2);

    if (sys.fireAlarm) lcd.print("FIRE ALARM");
    else if (sys.pressureAlarm) lcd.print("PRESSURE FAULT");
    else if (sys.motorFault) lcd.print("MOTOR OVERCURRENT");
    else if (sys.compressorFault) lcd.print("COMPRESSOR FAULT");
    else lcd.print("UNKNOWN FAULT");

    lastDisplay = currentMillis;
  }
}

// ===================== COMMUNICATION FUNCTIONS =====================
void sendRS485ToSlave(String command) {
  digitalWrite(slave_DE_RE, HIGH);
  delayMicroseconds(10);
  slaveRS485.println(command);
  slaveRS485.flush();
  delayMicroseconds(10);
  digitalWrite(slave_DE_RE, LOW);
  
  Serial.print("Slave TX: "); 
  Serial.println(command);
}

void processSlaveResponse() {
  unsigned long startTime = millis();
  String response = "";
  
  while (millis() - startTime < 500) {
    if (slaveRS485.available()) {
      char c = slaveRS485.read();
      if (isprint(c) || c == '\n' || c == '\r') {
        response += c;
      }
    }
  }
  
  response.trim();
  
  if (response.length() == 0) {
    slaveCommunicationError = true;
    Serial.println("Slave: No valid response");
    return;
  }
  
  if (response.indexOf("?") != -1 || response.length() > 200) {
    slaveCommunicationError = true;
    Serial.println("Slave: Garbage response received");
    return;
  }
  
  Serial.print("Slave RX: ");
  Serial.println(response);
  
  lastSlaveResponseTime = millis();
  slaveCommunicationError = false;
  
  if (response.startsWith("FUMIGATION")) {
    processFumigationCommand(response);
    return;
  }
  
  if (response.startsWith("LED")) {
    Serial.println("LED command ignored by master");
    return;
  }
  
  parseSlaveData(response);
}

void processFumigationCommand(String response) {
  response.trim();
  
  Serial.print("Processing fumigation command: ");
  Serial.println(response);
  
  if (response.startsWith("FUMIGATION START")) {
    int lastSpaceIndex = response.lastIndexOf(' ');
    if (lastSpaceIndex != -1) {
      String durationStr = response.substring(lastSpaceIndex + 1);
      unsigned long minutes = durationStr.toInt();
      
      if (minutes > 0 && minutes <= 360) {
        sys.fumigationMode = true;
        sys.fumigationStartTime = millis();
        sys.fumigationDuration = minutes * 60000UL;
        Serial.print("FUMIGATION MODE ACTIVATED for ");
        Serial.print(minutes);
        Serial.println(" minutes");
        
        setVFDFrequency(50.0);
        return;
      } else {
        Serial.println("Invalid fumigation duration");
      }
    }
    return;
  }
  
  if (response.startsWith("FUMIGATION:ON")) {
    sys.fumigationMode = true;
    sys.fumigationStartTime = millis();
    
    if (response.indexOf("TIME:") != -1) {
      int timeStart = response.indexOf("TIME:") + 5;
      int timeEnd = response.indexOf("min", timeStart);
      if (timeEnd != -1) {
        String timeStr = response.substring(timeStart, timeEnd);
        unsigned long minutes = timeStr.toInt();
        sys.fumigationDuration = minutes * 60000UL;
        Serial.print("FUMIGATION MODE ACTIVATED for ");
        Serial.print(minutes);
        Serial.println(" minutes");
      } else {
        sys.fumigationDuration = 30 * 60000UL;
        Serial.println("FUMIGATION MODE ACTIVATED for 30 minutes (default)");
      }
    } else {
      sys.fumigationDuration = 30 * 60000UL;
      Serial.println("FUMIGATION MODE ACTIVATED for 30 minutes (default)");
    }
    
    setVFDFrequency(50.0);
    return;
  }
  
  if (response.startsWith("FUMIGATION:OFF") || response == "FUMIGATION STOP") {
    sys.fumigationMode = false;
    Serial.println("FUMIGATION MODE DEACTIVATED");
    
    setVFDFrequency(20.0);
    return;
  }
  
  if (response.startsWith("FUMIGATION")) {
    int spaceIndex = response.indexOf(' ');
    if (spaceIndex != -1) {
      String modeStr = response.substring(spaceIndex + 1);
      modeStr.trim();
      
      if (modeStr == "1" || modeStr.equalsIgnoreCase("ON")) {
        sys.fumigationMode = true;
        sys.fumigationStartTime = millis();
        sys.fumigationDuration = 30 * 60000UL;
        Serial.println("FUMIGATION MODE ACTIVATED (simple format) for 30 minutes");
        setVFDFrequency(50.0);
        return;
      } 
      else if (modeStr == "0" || modeStr.equalsIgnoreCase("OFF")) {
        sys.fumigationMode = false;
        Serial.println("FUMIGATION MODE DEACTIVATED");
        setVFDFrequency(20.0);
        return;
      }
    }
  }
  
  Serial.print("Unknown fumigation command format: ");
  Serial.println(response);
}

void parseSlaveData(String response) {
  float oldTemp = sys.temperature;
  float oldHum = sys.humidity;
  float oldTempSP = sys.tempSP;
  float oldHumSP = sys.humSP;
  int oldNightMode = sys.nightModeSlave;
  
  parseField(response, "TSP:", sys.tempSP, 15.0, 35.0);
  parseField(response, "HSP:", sys.humSP, 30.0, 80.0);
  parseField(response, "SLAVE_TEMP:", sys.temperature, -40.0, 80.0);
  parseField(response, "SLAVE_HUM:", sys.humidity, 0.0, 100.0);
  
  int nightModeValue = 0;
  if (parseField(response, "NIGHT:", nightModeValue, 0, 1)) {
    sys.nightModeSlave = nightModeValue;
  }
  
  Serial.print("Parsed - T: ");
  Serial.print(sys.temperature);
  Serial.print("C, H: ");
  Serial.print(sys.humidity);
  Serial.print("%, TSP: ");
  Serial.print(sys.tempSP);
  Serial.print("C, HSP: ");
  Serial.print(sys.humSP);
  Serial.print("%, Night: ");
  Serial.println(sys.nightModeSlave);
}

bool parseField(String response, String key, float &value, float minVal, float maxVal) {
  if (response.indexOf(key) != -1) {
    int start = response.indexOf(key) + key.length();
    int end = response.indexOf(',', start);
    if (end == -1) end = response.length();
    
    String valueStr = response.substring(start, end);
    valueStr.trim();
    
    float newValue = valueStr.toFloat();
    
    if (newValue >= minVal && newValue <= maxVal) {
      value = newValue;
      return true;
    } else {
      Serial.print("Invalid ");
      Serial.print(key);
      Serial.print(" value: ");
      Serial.println(valueStr);
    }
  }
  return false;
}

bool parseField(String response, String key, int &value, int minVal, int maxVal) {
  if (response.indexOf(key) != -1) {
    int start = response.indexOf(key) + key.length();
    int end = response.indexOf(',', start);
    if (end == -1) end = response.length();
    
    String valueStr = response.substring(start, end);
    valueStr.trim();
    
    int newValue = valueStr.toInt();
    
    if (newValue >= minVal && newValue <= maxVal) {
      value = newValue;
      return true;
    } else {
      Serial.print("Invalid ");
      Serial.print(key);
      Serial.print(" value: ");
      Serial.println(valueStr);
    }
  }
  return false;
}

void handleSlaveCommunication() {
  static bool wasInErrorState = false;
  static unsigned long lastRecoveryAttempt = 0;
  static unsigned long lastSlaveComm = 0;
  
  if (millis() - lastSlaveComm >= 5000) {
    lastSlaveComm = millis();
    
    delay(200);
    
    sendRS485ToSlave("STATUS");
    processSlaveResponse();
    
    if (slaveCommunicationError) {
      if (millis() - lastRecoveryAttempt > 15000) {
        Serial.println("Attempting slave communication recovery...");
        sendRS485ToSlave("PING");
        lastRecoveryAttempt = millis();
      }
      
      if (!wasInErrorState) {
        Serial.println("Slave communication lost - using XY-MD03 sensor");
        useMasterOverride = true;
        wasInErrorState = true;
        
        if (readXYMD03Sensor()) {
          Serial.println("Fallback to XY-MD03 successful");
        }
      }
    }
    else if (wasInErrorState) {
      Serial.println("Slave communication restored");
      useMasterOverride = false;
      wasInErrorState = false;
    }
  }
  
  if (slaveCommunicationError && millis() - lastXYMD03ReadTime >= XY_MD03_READ_INTERVAL) {
    lastXYMD03ReadTime = millis();
    if (readXYMD03Sensor()) {
      Serial.println("Using XY-MD03 sensor data due to slave communication error");
    } else {
      Serial.println("XY-MD03 sensor also failed!");
    }
  }
}

// ===================== HARDWARE INIT =====================
void initHardware() {
  pinMode(ac1CurrentPin, INPUT);
  pinMode(ac2CurrentPin, INPUT);
  pinMode(heaterRCurrentPin, INPUT);
  pinMode(heaterYCurrentPin, INPUT);
  pinMode(heaterBCurrentPin, INPUT);
  pinMode(motorCurrentPin, INPUT);
  
  pinMode(lowPressurePin, INPUT_PULLUP);
  pinMode(highPressurePin, INPUT_PULLUP);
  pinMode(fireSignalPin, INPUT_PULLUP);
  
  pinMode(slave_DE_RE, OUTPUT);
  pinMode(vfd_DE_RE, OUTPUT);
  digitalWrite(slave_DE_RE, LOW);
  digitalWrite(vfd_DE_RE, LOW);

  pinMode(ac1Pin, OUTPUT); pinMode(ac2Pin, OUTPUT);
  pinMode(heaterRPin, OUTPUT); pinMode(heaterYPin, OUTPUT); pinMode(heaterBPin, OUTPUT);
  pinMode(blowerRelayPin, OUTPUT); pinMode(compressorPin, OUTPUT);
  pinMode(damperPWMPin, OUTPUT); pinMode(chwValvePWMPin, OUTPUT);

  pinMode(setButtonPin, INPUT_PULLUP);
  pinMode(upButtonPin, INPUT_PULLUP);
  pinMode(downButtonPin, INPUT_PULLUP);
  pinMode(enterButtonPin, INPUT_PULLUP);

  setButton.attach(setButtonPin, INPUT_PULLUP);
  setButton.interval(25);
  upButton.attach(upButtonPin, INPUT_PULLUP);
  upButton.interval(25);
  downButton.attach(downButtonPin, INPUT_PULLUP);
  downButton.interval(25);
  enterButton.attach(enterButtonPin, INPUT_PULLUP);
  enterButton.interval(25);

  digitalWrite(ac1Pin, HIGH); digitalWrite(ac2Pin, HIGH);
  digitalWrite(heaterRPin, HIGH); digitalWrite(heaterYPin, HIGH); digitalWrite(heaterBPin, HIGH);
  digitalWrite(blowerRelayPin, HIGH); digitalWrite(compressorPin, HIGH);

  Serial.begin(9600);
  Wire.begin();
  
  slaveRS485.begin(9600);
  vfdRS485.begin(9600);
  
  node.begin(VFD_ADDRESS, vfdRS485);
  
  node.preTransmission([]() {
    digitalWrite(vfd_DE_RE, HIGH);
  });
  
  node.postTransmission([]() {
    digitalWrite(vfd_DE_RE, LOW);
  });
}

// ===================== EEPROM FUNCTIONS =====================
void initEEPROM() {
  if (!isEEPROMValid()) {
    Serial.println("EEPROM: Loading defaults");
    loadDefaultValues();
  } else {
    Serial.println("EEPROM: Loading saved values");
    loadSavedParameters();
  }
}

bool isEEPROMValid() {
  uint16_t magic = 0;
  EEPROM.get(eeAddr.MAGIC_NUMBER, magic);
  return (magic == EEPROM_MAGIC);
}

void markEEPROMValid() {
  EEPROM.put(eeAddr.MAGIC_NUMBER, EEPROM_MAGIC);
}

void loadDefaultValues() {
  tempSetPoint = 22.0;
  humSetPoint = 55.0;
  vfdFrequency = 20.0;
  hgbOnMs = 30000;
  
  saveAllParameters();
  Serial.println("EEPROM: Default values set");
}

void loadSavedParameters() {
  EEPROM.get(eeAddr.TEMP_SETPOINT, tempSetPoint);
  EEPROM.get(eeAddr.HUM_SETPOINT, humSetPoint);
  EEPROM.get(eeAddr.VFD_FREQUENCY, vfdFrequency);
  EEPROM.get(eeAddr.HGB_ON_TIME, hgbOnMs);
  
  Serial.println("EEPROM: Parameters loaded");
  Serial.print("Temp SP: "); Serial.println(tempSetPoint);
  Serial.print("Hum SP: "); Serial.println(humSetPoint);
  Serial.print("VFD Freq: "); Serial.println(vfdFrequency);
  Serial.print("HGB Time: "); Serial.println(hgbOnMs);
}

void saveAllParameters() {
  EEPROM.put(eeAddr.TEMP_SETPOINT, tempSetPoint);
  EEPROM.put(eeAddr.HUM_SETPOINT, humSetPoint);
  EEPROM.put(eeAddr.VFD_FREQUENCY, vfdFrequency);
  EEPROM.put(eeAddr.HGB_ON_TIME, hgbOnMs);
  markEEPROMValid();
  
  Serial.println("EEPROM: All parameters saved");
}

// ===================== UTILITY FUNCTIONS =====================
void checkSerialCommands() {
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    command.toUpperCase();
    
    if (command == "STATUS") {
      Serial.println("===== SYSTEM STATUS =====");
      Serial.print("Temperature: "); Serial.print(sys.temperature); Serial.println(" °C");
      Serial.print("Humidity: "); Serial.print(sys.humidity); Serial.println(" %");
      Serial.print("VFD Frequency: "); Serial.print(vfdFrequency); Serial.println(" Hz");
      Serial.print("VFD Running: "); Serial.println(vfdRunning ? "YES" : "NO");
      Serial.print("VFD Comm Error: "); Serial.println(vfdCommunicationError ? "YES" : "NO");
      Serial.print("AC1: "); Serial.println(sys.ac1State ? "ON" : "OFF");
      Serial.print("AC2: "); Serial.println(sys.ac2State ? "ON" : "OFF");
      Serial.print("Blower Running: "); Serial.println(sys.blowerRunning ? "YES" : "NO");
      
      checkVFDStatus();
    }
    else if (command == "RESET") {
      Serial.println("Resetting system...");
      resetSystemState();
    }
    else if (command.startsWith("SETFREQ")) {
      float newFreq = command.substring(7).toFloat();
      setVFDFrequency(newFreq);
    }
    else if (command == "STOP") {
      blowerOff();
    }
    else if (command == "START") {
      blowerOn();
    }
    else if (command == "VFDSTATUS") {
      checkVFDStatus();
    }
    else if (command == "VFD_RESET") {
      resetVFD();
    }
    else {
      Serial.println("Unknown command. Available: STATUS, RESET, SETFREQ, STOP, START, VFDSTATUS, VFD_RESET");
    }
  }
}

void resetSystemState() {
  digitalWrite(ac1Pin, HIGH);
  digitalWrite(ac2Pin, HIGH);
  digitalWrite(heaterRPin, HIGH);
  digitalWrite(heaterYPin, HIGH);
  digitalWrite(heaterBPin, HIGH);
  digitalWrite(compressorPin, HIGH);
  
  stopVFD();
  digitalWrite(blowerRelayPin, HIGH);
  
  sys.ac1State = false;
  sys.ac2State = false;
  sys.blowerRunning = false;
  sys.hgbActive = false;
  sys.pressureAlarm = false;
  sys.fireAlarm = false;
  sys.compressorFault = false;
  sys.motorFault = false;
  sys.nightModeInitialized = false;
  
  sys.ac1OffTime = millis();
  sys.ac2OffTime = millis();
  sys.hgbLockoutUntil = 0;
  
  setVFDFrequency(20.0);
  
  Serial.println("System state reset to defaults");
}

void debugSetpointChanges() {
  static float lastTempSP = 0, lastHumSP = 0;
  static bool lastOverride = false;
  
  if (sys.tempSP != lastTempSP) {
    Serial.print("Slave Temp SP changed to: ");
    Serial.println(sys.tempSP, 1);
    lastTempSP = sys.tempSP;
  }
  
  if (sys.humSP != lastHumSP) {
    Serial.print("Slave Hum SP changed to: ");
    Serial.println(sys.humSP);
    lastHumSP = sys.humSP;
  }
  
  if (useMasterOverride != lastOverride) {
    Serial.print("Master override: ");
    Serial.println(useMasterOverride ? "ENABLED" : "DISABLED");
    lastOverride = useMasterOverride;
  }
}

// ===================== CURRENT SENSING =====================
float readCurrent(int pin, float calibration) {
  int rawValue = analogRead(pin);
  float voltage = (rawValue / 1023.0) * 5.0;
  float current = voltage * calibration;
  return current;
}

void readAllCurrents() {
  sys.ac1Current = readCurrent(ac1CurrentPin, AC_CURRENT_CALIBRATION);
  sys.ac2Current = readCurrent(ac2CurrentPin, AC_CURRENT_CALIBRATION);
  sys.heaterRCurrent = readCurrent(heaterRCurrentPin, HEATER_CURRENT_CALIBRATION);
  sys.heaterYCurrent = readCurrent(heaterYCurrentPin, HEATER_CURRENT_CALIBRATION);
  sys.heaterBCurrent = readCurrent(heaterBCurrentPin, HEATER_CURRENT_CALIBRATION);
  sys.motorCurrent = readCurrent(motorCurrentPin, MOTOR_CURRENT_CALIBRATION);
  
  checkCurrentFaults();
}

void checkCurrentFaults() {
 if (sys.ac1Current > AC_CURRENT_MAX && sys.ac1State) {
    Serial.print("AC1 Overcurrent: "); Serial.print(sys.ac1Current); Serial.println("A");
    sys.ac1Fault = true;
    sys.ac1FaultTime = millis();
    sys.ac1State = false;
    digitalWrite(ac1Pin, HIGH);
  }
  
  if (sys.ac2Current > AC_CURRENT_MAX && sys.ac2State) {
    Serial.print("AC2 Overcurrent: "); Serial.print(sys.ac2Current); Serial.println("A");
    sys.ac2Fault = true;
    sys.ac2FaultTime = millis();
    sys.ac2State = false;
    digitalWrite(ac2Pin, HIGH);
  }
  
  if (sys.heaterRCurrent > HEATER_CURRENT_MAX && digitalRead(heaterRPin) == LOW) {
    Serial.print("Heater R Overcurrent: "); Serial.print(sys.heaterRCurrent); Serial.println("A");
    digitalWrite(heaterRPin, HIGH);
  }
  
  if (sys.heaterYCurrent > HEATER_CURRENT_MAX && digitalRead(heaterYPin) == LOW) {
    Serial.print("Heater Y Overcurrent: "); Serial.print(sys.heaterYCurrent); Serial.println("A");
    digitalWrite(heaterYPin, HIGH);
  }
  
  if (sys.heaterBCurrent > HEATER_CURRENT_MAX && digitalRead(heaterBPin) == LOW) {
    Serial.print("Heater B Overcurrent: "); Serial.print(sys.heaterBCurrent); Serial.println("A");
    digitalWrite(heaterBPin, HIGH);
  }
  
  if (sys.motorCurrent > MOTOR_CURRENT_MAX && sys.blowerRunning) {
    Serial.print("Motor Overcurrent: "); Serial.print(sys.motorCurrent); Serial.println("A");
    sys.motorFault = true;
  }
}

// ===================== STEPPER MOTOR FUNCTIONS =====================
const byte stepSequence[4][4] = {
  {1, 0, 0, 0},
  {0, 1, 0, 0},
  {0, 0, 1, 0},
  {0, 0, 0, 1}
};

void stepMotor(int stepPattern) {
  digitalWrite(IN1_PIN, stepSequence[stepPattern][0]);
  digitalWrite(IN2_PIN, stepSequence[stepPattern][1]);
  digitalWrite(IN3_PIN, stepSequence[stepPattern][2]);
  digitalWrite(IN4_PIN, stepSequence[stepPattern][3]);
  delay(3);
}

void step(bool direction) {
  static int currentStep = 0;
  
  if (direction) {
    currentStep = (currentStep + 1) % 4;
  } else {
    currentStep = (currentStep - 1 + 4) % 4;
  }
  
  stepMotor(currentStep);
}

void eevOpen(int steps) {
  for (int i = 0; i < steps; i++) {
    step(true);
    valvePosition++;
    if (valvePosition >= MAX_STEPS) break;
  }
}

void eevClose(int steps) {
  for (int i = 0; i < steps; i++) {
    step(false);
    valvePosition--;
    if (valvePosition <= 0) break;
  }
}

// ===================== DS18B20 SENSOR FUNCTIONS =====================
void findDS18B20Sensors() {
  Serial.println("=== DS18B20 SENSOR IDENTIFICATION ===");
  
  if (loadSensorAssignmentsFromEEPROM()) {
    Serial.println("Loaded sensor assignments from EEPROM");
    
    if (verifySensorAssignments()) {
      Serial.println("All assigned sensors are present - using saved assignments");
      printSensorAssignments();
      return;
    } else {
      Serial.println("Some assigned sensors are missing - need to reassign");
    }
  }
  
  sensors_CHW.begin();
  numberOfSensors = sensors_CHW.getDeviceCount();
  Serial.print("Found ");
  Serial.print(numberOfSensors);
  Serial.println(" temperature sensors");
  
  if (numberOfSensors == 0) {
    Serial.println("ERROR: No DS18B20 sensors found!");
    return;
  }
  
  memset(chwInletAddr, 0, 8);
  memset(chwOutletAddr, 0, 8);
  memset(coilInletAddr, 0, 8);
  memset(coilOutletAddr, 0, 8);
  
  DeviceAddress foundAddresses[4];
  int foundCount = 0;
  
  byte addr[8];
  for (int i = 0; i < numberOfSensors && foundCount < 4; i++) {
    if (sensors_CHW.getAddress(addr, i)) {
      memcpy(foundAddresses[foundCount], addr, 8);
      foundCount++;
    }
  }
  
  if (foundCount == 4) {
    Serial.println("4 sensors found - starting manual assignment");
    manualSensorAssignment(foundAddresses, foundCount);
  } else {
    Serial.println("Using automatic temperature-based assignment");
    autoAssignSensorsByTemperature(foundAddresses, foundCount);
  }
  
  saveSensorAssignmentsToEEPROM();
  printSensorAssignments();
}

void printSensorAssignments() {
  Serial.println("=== CURRENT SENSOR ASSIGNMENTS ===");
  
  Serial.print("Chiller Inlet:    ");
  if (isAddressValid(chwInletAddr)) {
    printAddress(chwInletAddr);
    Serial.print(" - Temp: ");
    Serial.print(sensors_CHW.getTempC(chwInletAddr));
    Serial.println("C");
  } else {
    Serial.println("NOT ASSIGNED");
  }
  
  Serial.print("Chiller Outlet:   ");
  if (isAddressValid(chwOutletAddr)) {
    printAddress(chwOutletAddr);
    Serial.print(" - Temp: ");
    Serial.print(sensors_CHW.getTempC(chwOutletAddr));
    Serial.println("C");
  } else {
    Serial.println("NOT ASSIGNED");
  }
  
  Serial.print("Coil Inlet:       ");
  if (isAddressValid(coilInletAddr)) {
    printAddress(coilInletAddr);
    Serial.print(" - Temp: ");
    Serial.print(sensors_CHW.getTempC(coilInletAddr));
    Serial.println("C");
  } else {
    Serial.println("NOT ASSIGNED");
  }
  
  Serial.print("Coil Outlet:      ");
  if (isAddressValid(coilOutletAddr)) {
    printAddress(coilOutletAddr);
    Serial.print(" - Temp: ");
    Serial.print(sensors_CHW.getTempC(coilOutletAddr));
    Serial.println("C");
  } else {
    Serial.println("NOT ASSIGNED");
  }
  Serial.println("==================================");
}

void printAddress(DeviceAddress deviceAddress) {
  for (uint8_t i = 0; i < 8; i++) {
    if (deviceAddress[i] < 16) Serial.print("0");
    Serial.print(deviceAddress[i], HEX);
  }
}

bool isAddressValid(DeviceAddress addr) {
  for (int i = 0; i < 8; i++) {
    if (addr[i] != 0) return true;
  }
  return false;
}

void manualSensorAssignment(DeviceAddress foundAddresses[], int foundCount) {
  Serial.println("Manual sensor assignment not yet implemented");
  if (foundCount >= 1) memcpy(chwInletAddr, foundAddresses[0], 8);
  if (foundCount >= 2) memcpy(chwOutletAddr, foundAddresses[1], 8);
  if (foundCount >= 3) memcpy(coilInletAddr, foundAddresses[2], 8);
  if (foundCount >= 4) memcpy(coilOutletAddr, foundAddresses[3], 8);
}

void autoAssignSensorsByTemperature(DeviceAddress foundAddresses[], int foundCount) {
  Serial.println("Auto sensor assignment by temperature not yet implemented");
  if (foundCount >= 1) memcpy(chwInletAddr, foundAddresses[0], 8);
  if (foundCount >= 2) memcpy(chwOutletAddr, foundAddresses[1], 8);
  if (foundCount >= 3) memcpy(coilInletAddr, foundAddresses[2], 8);
  if (foundCount >= 4) memcpy(coilOutletAddr, foundAddresses[3], 8);
}

bool loadSensorAssignmentsFromEEPROM() {
  uint16_t magic;
  EEPROM.get(eeAddr.SENSOR_MAGIC, magic);
  if (magic != SENSOR_MAGIC_VALUE) {
    Serial.println("No valid sensor assignments found in EEPROM");
    return false;
  }
  
  for (int i = 0; i < 8; i++) {
    chwInletAddr[i] = EEPROM.read(eeAddr.CHW_INLET_ADDR + i);
    chwOutletAddr[i] = EEPROM.read(eeAddr.CHW_OUTLET_ADDR + i);
    coilInletAddr[i] = EEPROM.read(eeAddr.COIL_INLET_ADDR + i);
    coilOutletAddr[i] = EEPROM.read(eeAddr.COIL_OUTLET_ADDR + i);
  }
  
  return true;
}

void saveSensorAssignmentsToEEPROM() {
  for (int i = 0; i < 8; i++) {
    EEPROM.update(eeAddr.CHW_INLET_ADDR + i, chwInletAddr[i]);
    EEPROM.update(eeAddr.CHW_OUTLET_ADDR + i, chwOutletAddr[i]);
    EEPROM.update(eeAddr.COIL_INLET_ADDR + i, coilInletAddr[i]);
    EEPROM.update(eeAddr.COIL_OUTLET_ADDR + i, coilOutletAddr[i]);
  }
  
  EEPROM.put(eeAddr.SENSOR_MAGIC, SENSOR_MAGIC_VALUE);
  Serial.println("Sensor assignments saved to EEPROM");
}

bool verifySensorAssignments() {
  sensors_CHW.begin();
  int presentCount = 0;
  
  if (isAddressValid(chwInletAddr) && sensors_CHW.isConnected(chwInletAddr)) presentCount++;
  if (isAddressValid(chwOutletAddr) && sensors_CHW.isConnected(chwOutletAddr)) presentCount++;
  if (isAddressValid(coilInletAddr) && sensors_CHW.isConnected(coilInletAddr)) presentCount++;
  if (isAddressValid(coilOutletAddr) && sensors_CHW.isConnected(coilOutletAddr)) presentCount++;
  
  Serial.print("Verified ");
  Serial.print(presentCount);
  Serial.println(" out of 4 assigned sensors are present");
  
  return (presentCount == 4);
}

void readCHWTempsDS18B20() {
  sensors_CHW.requestTemperatures();

  if (numberOfSensors > 0) {
    sys.chwInletTemp = sensors_CHW.getTempC(chwInletAddr);
  } else {
    sys.chwInletTemp = -127.0;
  }
  if (numberOfSensors > 1) {
    sys.chwOutletTemp = sensors_CHW.getTempC(chwOutletAddr);
  } else {
    sys.chwOutletTemp = -127.0;
  }

  chwDeltaT = sys.chwOutletTemp - sys.chwInletTemp;

  Serial.print("CHW In: ");
  Serial.print(sys.chwInletTemp);
  Serial.print("C, Out: ");
  Serial.print(sys.chwOutletTemp);
  Serial.print("C, ΔT: ");
  Serial.print(chwDeltaT);
  Serial.println("C");
}

void checkManualFrequencyTimeout() {
  static unsigned long lastCheck = 0;
  unsigned long currentMillis = millis();
  
  if (currentMillis - lastCheck > 1000) {
    if (sys.vfdFrequencyManuallySet && (currentMillis - sys.lastManualFrequencySet > 30000)) {
      sys.vfdFrequencyManuallySet = false;
      Serial.println("Manual frequency control timeout, returning to auto");
    }
    lastCheck = currentMillis;
  }
}

void handleFumigationMode() {
  if (!sys.fumigationMode) return;
  
  unsigned long elapsed = millis() - sys.fumigationStartTime;
  if (elapsed >= sys.fumigationDuration) {
    sys.fumigationMode = false;
    setVFDFrequency(20.0);
    Serial.println("Fumigation time elapsed, returning to normal mode");
    return;
  }
  
  sys.fumigationRemaining = (sys.fumigationDuration - elapsed) / 1000;
  
  if (!sys.blowerRunning) {
    setVFDFrequency(50.0);
    startVFD();
    digitalWrite(blowerRelayPin, LOW);
    sys.blowerRunning = true;
    Serial.println("Fumigation: Blower started at max speed (50 Hz)");
  }
  
  static unsigned long lastVFDSetTime = 0;
  if (millis() - lastVFDSetTime >= 5000) {
    setVFDFrequency(50.0);
    lastVFDSetTime = millis();
    Serial.println("Fumigation: VFD frequency set to 50Hz (refresh)");
  }
  
  digitalWrite(ac1Pin, HIGH);
  digitalWrite(ac2Pin, HIGH);
  digitalWrite(heaterRPin, HIGH);
  digitalWrite(heaterYPin, HIGH);
  digitalWrite(heaterBPin, HIGH);
  digitalWrite(compressorPin, HIGH);
  
  if (sys.hgbActive) {
    eevClose(50);
    sys.hgbActive = false;
    Serial.println("Fumigation: HGB closed");
  }
  
  if (sys.chwValvePos > 0) {
    sys.chwValvePos = 0;
    analogWrite(chwValvePWMPin, 0);
    Serial.println("Fumigation: CHW valve closed");
  }
  
  analogWrite(damperPWMPin, damperMinPWM);
}

unsigned long getFumigationRemainingMinutes() {
  if (!sys.fumigationMode) return 0;
  unsigned long remainingMs = sys.fumigationDuration - (millis() - sys.fumigationStartTime);
  return remainingMs / 60000;
}

unsigned long getFumigationRemainingSeconds() {
  if (!sys.fumigationMode) return 0;
  unsigned long remainingMs = sys.fumigationDuration - (millis() - sys.fumigationStartTime);
  return (remainingMs / 1000) % 60;
}