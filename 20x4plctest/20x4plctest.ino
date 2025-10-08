// =============== HVAC CONTROLLER - DUAL RS485 VERSION ===============
// Features:
// - Separate RS485 modules for slave communication and VFD control
// - Receives temperature/humidity from XY-MD03 sensor via String commands
// - Allows override with local buttons
// - Temperature/Humidity PID control
// - Hot Gas Bypass (HGB) with configurable timing
// - Night Mode operation
// - Chilled Water Valve control
// - VFD frequency control via Modbus RTU protocol
// - 4-button interface with Bounce2 library for robust debouncing
// - Comprehensive safety monitoring with current sensing
// - 20x4 LCD Display with comprehensive information display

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

// ===================== SIMPLIFIED EEPROM CONFIG =====================
#define EEPROM_SIZE 32  // Only need small space

// EEPROM Address Mapping - only essential parameters
struct EEPROMAddresses {
  uint16_t TEMP_SETPOINT = 0;    // 4 bytes (float)
  uint16_t HUM_SETPOINT = 4;     // 4 bytes (float)  
  uint16_t VFD_FREQUENCY = 8;    // 4 bytes (float)
  uint16_t HGB_ON_TIME = 12;     // 4 bytes (unsigned long)

  // Sensor addresses (8 bytes each)
  uint16_t CHW_INLET_ADDR = 16;   // 8 bytes
  uint16_t CHW_OUTLET_ADDR = 24;  // 8 bytes  
  uint16_t COIL_INLET_ADDR = 32;  // 8 bytes
  uint16_t COIL_OUTLET_ADDR = 40; // 8 bytes
  
  uint16_t SENSOR_MAGIC = 48;    // 2 bytes (sensor validation)
  uint16_t MAGIC_NUMBER = 50;    // 2 bytes (system validation)
};

// Create an instance of the EEPROMAddresses struct
EEPROMAddresses eeAddr;

const uint16_t SENSOR_MAGIC_VALUE = 0xA5A5;
const uint16_t EEPROM_MAGIC = 0x55AA;  // Add this missing constant

// ===== ULN2003 Stepper Control Pins (for 5-wire unipolar stepper) =====
#define IN1_PIN  26 
#define IN2_PIN  27
#define IN3_PIN  28
#define IN4_PIN  29

// ===================== DISPLAY CONFIGURATION =====================
// 20x4 Display Screens
#define MAIN_SCREEN_1 0
#define MAIN_SCREEN_2 1
#define MAIN_SCREEN_3 2
#define MAIN_SCREEN_4 3
byte currentMainScreen = MAIN_SCREEN_1;
unsigned long lastScreenCycleTime = 0;
const unsigned long SCREEN_CYCLE_INTERVAL = 5000; // Cycle screens every 5 seconds

// For non-flickering display updates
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
#define ONE_WIRE_BUS_CHW 49 // Digital pin for CHW DS18B20 sensors
OneWire oneWire_CHW(ONE_WIRE_BUS_CHW);
DallasTemperature sensors_CHW(&oneWire_CHW);

// Arrays to hold device addresses for each sensor
DeviceAddress chwInletAddr, chwOutletAddr, coilInletAddr, coilOutletAddr;
int numberOfSensors = 0; // Counter for found sensors
float chwDeltaT = 0.0; // Store the calculated Delta-T
long valvePosition = 0; // Track single valve position
const long MAX_STEPS = 200; // Adjust for full open position

// ===================== HARDWARE CONFIGURATION =====================
// ----- Sensors -----
// XY-MD03 Temperature/Humidity Sensor Configuration
unsigned long lastXYMD03ReadTime = 0;
const unsigned long XY_MD03_READ_INTERVAL = 2000; // Read every 2 seconds
bool xyMd03SensorError = false;

const int velPin = A2, pressurePin = A3;
const int refrigerantTemp1Pin = A14, refrigerantTemp2Pin = A15;

// ===================== CURRENT SENSOR CONFIGURATION =====================
// Current sensor pins (SCT-013 30A/1V)
const int ac1CurrentPin = A8;    // AC1 compressor current
const int ac2CurrentPin = A9;    // AC2 compressor current
const int heaterRCurrentPin = A10; // Heater R phase current
const int heaterYCurrentPin = A11; // Heater Y phase current
const int heaterBCurrentPin = A12; // Heater B phase current
const int motorCurrentPin = A13;   // Blower motor current

// Current thresholds (in Amps)
const float AC_CURRENT_MAX = 30.0;
const float HEATER_CURRENT_MAX = 40.0;
const float MOTOR_CURRENT_MAX = 40.0;

// Current calibration factors
const float AC_CURRENT_CALIBRATION = 30.0;
const float HEATER_CURRENT_CALIBRATION = 30.0;
const float MOTOR_CURRENT_CALIBRATION = 30.0;

// ----- Dual RS485 Communication -----
// For Slave Communication (String protocol)
SoftwareSerial slaveRS485(10, 11);
const int slave_DE_RE = 2;

// For VFD Modbus Communication
SoftwareSerial vfdRS485(8, 9);
const int vfd_DE_RE = 3;

// ModbusMaster for VFD
ModbusMaster node;
const byte VFD_ADDRESS = 1;

// Communication monitoring
unsigned long lastSlaveResponseTime = 0;
const unsigned long SLAVE_TIMEOUT = 30000;
bool slaveCommunicationError = false;

// VFD Communication - Simplified
unsigned long lastVFDUpdateTime = 0;
const unsigned long VFD_UPDATE_INTERVAL = 5000;
float vfdFrequency = 20.0; // Default frequency
bool vfdCommunicationError = false;
bool vfdRunning = false; // Track VFD running state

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
// Using I2C LCD at address 0x27, 20x4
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
  const unsigned long HOLD_THRESHOLD = 1000; // 1 second for hold
  bool rapidFireActive = false;
  unsigned long lastRapidFire = 0;
  const unsigned long RAPID_FIRE_INTERVAL = 200; // 200ms between rapid fires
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
// ----- PID Controllers -----
double chwInput, chwOutput, chwSetpoint;
PID chwPID(&chwInput, &chwOutput, &chwSetpoint, 2.0, 0.5, 1.0, DIRECT);

// ----- Operating Parameters -----
float tempSetPoint = 22.0, humSetPoint = 55.0;
bool useSetpointOffsets = true;
bool enableLTDMS = true;
bool useMasterOverride = false;

// ----- Timing Parameters -----
unsigned long compressorRestartDelayMs = 10000; //ac on delay
unsigned long hgbOnMs = 30000;
unsigned long hgbRelockMs = 15000;

// ----- Damper Control -----
int damperMinPWM = 25;
int damperMaxPWMManual = 128;
float ltdmsStart = -1.0, ltdmsStop = -6.0;

// ===================== SYSTEM STATE =====================
struct {
  // Sensor readings
  float temperature = 0, humidity = 0;
  float velocity = 0, pressure = 0;
  float chwInletTemp = 0, chwOutletTemp = 0;
  bool fumigationMode = false; // Added to sys struct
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
  bool hgbActive = false;              // Single HGB state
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
  unsigned long fumigationDuration; // in milliseconds
  unsigned long fumigationRemaining; // in seconds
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
// Volatile flags for button presses (set by ISR, cleared in main loop)
volatile bool setButtonPressed = false;
volatile bool upButtonPressed = false;
volatile bool downButtonPressed = false;
volatile bool enterButtonPressed = false;

volatile bool setButtonReleased = false;
volatile bool upButtonReleased = false;
volatile bool downButtonReleased = false;
volatile bool enterButtonReleased = false;

ISR(TIMER2_COMPA_vect) {
    // Update button states
    setButton.update();
    upButton.update();
    downButton.update();
    enterButton.update();

    // Detect button presses
    if (setButton.fell()) setButtonPressed = true;
    if (upButton.fell()) upButtonPressed = true;
    if (downButton.fell()) downButtonPressed = true;
    if (enterButton.fell()) enterButtonPressed = true;
    
    // Detect button releases
    if (setButton.rose()) setButtonReleased = true;
    if (upButton.rose()) upButtonReleased = true;
    if (downButton.rose()) downButtonReleased = true;
    if (enterButton.rose()) enterButtonReleased = true;
}

// ===================== CORE FUNCTIONS =====================
void setup() {
  // Initialize watchdog later in setup, not at the beginning
  // wdt_enable(WDTO_8S); // Move this later
  
  // ULN2003 setup
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);
  
  // Initialize all pins LOW
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, LOW);
  digitalWrite(IN4_PIN, LOW);

  initHardware();
  // Initialize EEPROM (very simple now)
  initEEPROM();
  
  // Use the loaded values directly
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
  
  // Initialize display trackers
  resetDisplayTrackers();
  lcd.clear();

  // Configure Timer1 for 10ms interrupts
  noInterrupts();
  TCCR2A = 0;
  TCCR2B = 0;
  OCR2A = 155;  // 10ms at 16MHz, prescaler 1024
  TCCR2A |= (1 << WGM21);
  TCCR2B |= (1 << CS22) | (1 << CS21) | (1 << CS20);
  TIMSK2 |= (1 << OCIE2A);
  interrupts();
 
  delay(1000);
}

void loop() {
  static unsigned long lastDebugPrint = 0;
  

  unsigned long currentMillis = millis();
  
  // Print debug info every 5 seconds
  if (currentMillis - lastDebugPrint > 5000) {
    Serial.print("System running, millis: ");
    Serial.println(currentMillis);
    lastDebugPrint = currentMillis;
  }
  
  // Process button flags set by ISR
  processButtonFlags(currentMillis);
  
  // Check if fumigation mode is active
  if (sys.fumigationMode) {
    handleFumigationMode();
  } else {
    // MEDIUM PRIORITY: Control logic
    if (currentMillis - lastControlTime >= 200) {
      lastControlTime = currentMillis;
      readSensors();
      readCHWTempsDS18B20();
      handleNormalMode();
    }
  }
  
  // LOWER PRIORITY: Communication and display
  if (currentMillis - lastCommTime >= 3000) {
    lastCommTime = currentMillis;
    handleSlaveCommunication();
  }
  
  if (currentMillis - lastDisplayTime >= 500) {
    lastDisplayTime = currentMillis;
    updateDisplay();
  }
  
  // OTHER tasks (these should be non-blocking)
  checkVFDHeartbeat();
  recoverVFDCommunication();
  checkSerialCommands();
  debugSetpointChanges();
  checkManualFrequencyTimeout();
  
  unsigned long loopTime = millis() - lastLoopTime;
  if (loopTime > 100) { // Only print if loop takes >100ms
    Serial.print("Loop time: ");
    Serial.print(loopTime);
    Serial.println("ms - TOO LONG!");
  }
  lastLoopTime = millis();
}
// ADD THIS MISSING FUNCTION:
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
// Process button flags set by the interrupt service routine
void processButtonFlags(unsigned long currentMillis) {
  // Process SET button
  if (setButtonPressed) {
    setButtonPressed = false;
    processButtonState(setBtnHandler, handleSetButtonAction, currentMillis);
  }
  if (setButtonReleased) {
    setButtonReleased = false;
    resetButtonState(setBtnHandler);
  }

  // Process UP button
  if (upButtonPressed) {
    upButtonPressed = false;
    processButtonState(upBtnHandler, handleUpButtonAction, currentMillis);
  }
  if (upButtonReleased) {
    upButtonReleased = false;
    resetButtonState(upBtnHandler);
  }

  // Process DOWN button
  if (downButtonPressed) {
    downButtonPressed = false;
    processButtonState(downBtnHandler, handleDownButtonAction, currentMillis);
  }
  if (downButtonReleased) {
    downButtonReleased = false;
    resetButtonState(downBtnHandler);
  }

  // Process ENTER button
  if (enterButtonPressed) {
    enterButtonPressed = false;
    processButtonState(enterBtnHandler, handleEnterButtonAction, currentMillis);
  }
  if (enterButtonReleased) {
    enterButtonReleased = false;
    resetButtonState(enterBtnHandler);
  }
}

// Reset button state when released
void resetButtonState(ButtonHandler &handler) {
  handler.state = BUTTON_IDLE;
  handler.rapidFireActive = false;
  handler.pressStartTime = 0;
  handler.lastRapidFire = 0;
}


// ===================== XY-MD03 SENSOR FUNCTIONS (STRING COMMANDS) =====================
bool readXYMD03Sensor() {
  String response = "";

  // --- Send READ command ---
  digitalWrite(slave_DE_RE, HIGH);   // Enable transmit
  slaveRS485.print("READ\r\n");      // Send command
  delay(10);
  digitalWrite(slave_DE_RE, LOW);    // Back to receive mode

  // --- Wait for reply ---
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

      // Remove units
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

      return true;  // success
    }
  }

  xyMd03SensorError = true;
  Serial.println("XY-MD03: Invalid/No response");
  return false;  // failed
}



// ===================== BUTTON ACTION HANDLERS =====================
void handleUpButtonAction(bool isHold, bool isRapidFire) {
  if (isHold && isRapidFire) {
    adjustSetting(5);
    updateDisplay(); // Force immediate update for rapid fire
  } else {
    adjustSetting(1);
    updateDisplay(); // Force immediate update for single press
  }
}

void handleDownButtonAction(bool isHold, bool isRapidFire) {
  if (isHold && isRapidFire) {
    adjustSetting(-5);
    updateDisplay(); // Force immediate update for rapid fire
  } else {
    adjustSetting(-1);
    updateDisplay(); // Force immediate update for single press
  }
}

void handleSetButtonAction(bool isHold, bool isRapidFire) {
  if (!isHold) {
    handleSetButton();
    updateDisplay(); // Force immediate update after menu change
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
    updateDisplay(); // Force immediate update
  }
}

void handleSetButton() {
  switch(currentMenu) {
    case MAIN_SCREEN: 
      currentMenu = SET_TEMP; 
      lcd.clear();
      break;
    case SET_TEMP:    
      currentMenu = SET_HUM; 
      lcd.clear();
      break;
    case SET_HUM:     
      currentMenu = SET_FREQ; 
      lcd.clear();
      break;
    case SET_FREQ:    
      currentMenu = SET_HGB; 
      lcd.clear();
      break;
    case SET_HGB:     
      currentMenu = SET_OVERRIDE; 
      lcd.clear();
      break;
    case SET_OVERRIDE: 
      currentMenu = MAIN_SCREEN; 
      lcd.clear();
      // Sync changes when exiting menu system
      if (useMasterOverride) {
        syncManualSetpointsToSlave();
      }
      break;
  }
}
void adjustSetting(int direction) {
  switch(currentMenu) {
    case SET_TEMP:
      tempSetPoint = constrain(tempSetPoint + (0.1 * direction), 18.0, 30.0);
      // Save immediately to EEPROM (uses EEPROM.update() internally)
      EEPROM.put(eeAddr.TEMP_SETPOINT, tempSetPoint);
      Serial.print("Temp SP saved: "); Serial.println(tempSetPoint);
      break;
      
    case SET_HUM:
      humSetPoint = constrain(humSetPoint + direction, 30, 80);
      // Save immediately to EEPROM
      EEPROM.put(eeAddr.HUM_SETPOINT, humSetPoint);
      Serial.print("Hum SP saved: "); Serial.println(humSetPoint);
      break;
      
    case SET_FREQ:
      vfdFrequency = constrain(vfdFrequency + direction, 20, 50);
      // Save immediately to EEPROM
      EEPROM.put(eeAddr.VFD_FREQUENCY, vfdFrequency);
      Serial.print("VFD Freq saved: "); Serial.println(vfdFrequency);
      
      sys.vfdFrequencyManuallySet = true;
      sys.lastManualFrequencySet = millis();
      setVFDFrequency(vfdFrequency);
      break;
      
    case SET_HGB:
      hgbOnMs = constrain(hgbOnMs + (5000 * direction), 10000, 180000);
      // Save immediately to EEPROM
      EEPROM.put(eeAddr.HGB_ON_TIME, hgbOnMs);
      Serial.print("HGB Time saved: "); Serial.println(hgbOnMs);
      break;
      
    case SET_OVERRIDE:
      useMasterOverride = !useMasterOverride;
      // Note: Override state is not saved to EEPROM (it's runtime only)
      break;
  }
}
void syncManualSetpointsToSlave() {
  if (!slaveCommunicationError && useMasterOverride) {
    String command = "SET:TSP:" + String(tempSetPoint, 1) + ",HSP:" + String(humSetPoint, 0);
    sendRS485ToSlave(command);
    Serial.println("Syncing manual setpoints to slave: " + command);
  }
}

// ===================== VFD COMMUNICATION FUNCTIONS (SIMPLIFIED) =====================
void initializeVFD() {
    Serial.println("Initializing VFD...");
    delay(2000); // Allow more time for VFD to boot
    
    // Set communication parameters
    digitalWrite(vfd_DE_RE, HIGH);
    delayMicroseconds(100);
    
    // 1. Set Baud Rate to 9600 (H0.00 = 0x1300)
    node.writeSingleRegister(0x1300, 1);  // 1 = 9600 bps
    delay(100);
    
    // 2. Set Data Format to 8-N-1 (H0.01 = 0x1301)
    node.writeSingleRegister(0x1301, 3);  // 3 = 8-N-1
    delay(100);
    
    digitalWrite(vfd_DE_RE, LOW);
    
    // Wait a moment for parameters to take effect
    delay(500);
    
    // Now set control sources
    digitalWrite(vfd_DE_RE, HIGH);
    delayMicroseconds(100);
    
    // 3. Set Run Command Source to Communication (b1.00 = 0x0200)
    node.writeSingleRegister(0x0200, 2);
    delay(100);
    
    // 4. Set Frequency Command Source to Communication (b0.01 = 0x0101)  
    node.writeSingleRegister(0x0101, 3);
    delay(100);
    
    digitalWrite(vfd_DE_RE, LOW);
    
    Serial.println("VFD parameters initialized: 9600 bps, 8-N-1, COMM mode");
}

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
    
    node.writeSingleRegister(0x2000, 0x0005);  // Slowdown stop command
    
    digitalWrite(vfd_DE_RE, LOW);
    
    Serial.println("VFD Stopped Successfully");
    vfdRunning = false;
    sys.blowerRunning = false;
}

void resetVFD() {
    digitalWrite(vfd_DE_RE, HIGH);
    delayMicroseconds(100);
    
    node.writeSingleRegister(0x2000, 0x0007);  // Fault reset command
    
    digitalWrite(vfd_DE_RE, LOW);
    
    Serial.println("VFD Reset Command Sent");
}

void checkVFDStatus() {
    digitalWrite(vfd_DE_RE, HIGH);
    delayMicroseconds(100);
    
    uint8_t result = node.readHoldingRegisters(0x2100, 3);
    
    digitalWrite(vfd_DE_RE, LOW);

    if (result == node.ku8MBSuccess) {
        uint16_t runStatus = node.getResponseBuffer(0);
        uint16_t faultCode = node.getResponseBuffer(2);
        
        vfdRunning = (runStatus == 0x0001);
        sys.blowerRunning = vfdRunning;
        Serial.print("VFD Status - Running: ");
        Serial.println(vfdRunning ? "YES" : "NO");
        
        if (faultCode != 0x0000) {
            Serial.print("VFD Fault detected: 0x");
            Serial.println(faultCode, HEX);
        }
    }
}

void handleVFDfault(uint16_t faultCode) {
    Serial.print("VFD Fault: 0x");
    Serial.println(faultCode, HEX);
    
    switch (faultCode) {
        case 0x0001:
            Serial.println("Overcurrent fault");
            sys.motorFault = true;
            break;
        case 0x0002:
            Serial.println("Overvoltage fault");
            break;
        case 0x0003:
            Serial.println("Undervoltage fault");
            break;
        case 0x0004:
            Serial.println("Inverter overload");
            break;
        case 0x0005:
            Serial.println("Motor overload");
            sys.motorFault = true;
            break;
        case 0x0006:
            Serial.println("Input phase loss");
            break;
        case 0x0007:
            Serial.println("Output phase loss");
            sys.motorFault = true;
            break;
        case 0x0008:
            Serial.println("Overheat fault");
            break;
        default:
            Serial.println("Unknown fault");
            break;
    }
}

void checkVFDHeartbeat() {
    static unsigned long lastHeartbeatCheck = 0;
    if (millis() - lastHeartbeatCheck > 10000) { // Every 10 seconds
        lastHeartbeatCheck = millis();
        if (vfdRunning) {
            checkVFDStatus();
        }
    }
}

void recoverVFDCommunication() {
    // This function is now empty - no recovery attempts
}
void updateDisplay() {
   static unsigned long lastUpdate = 0;
  unsigned long currentMillis = millis();
  
  // ONLY throttle the MAIN screens, not menu screens where adjustments happen!
  if (currentMenu == MAIN_SCREEN && currentMillis - lastUpdate < 500) {
    return;
  }
  // For setting menus, update immediately on every call
  lastUpdate = currentMillis;

  // Auto-cycle main screens when in MAIN_SCREEN
  if (currentMenu == MAIN_SCREEN && millis() - lastScreenCycleTime > SCREEN_CYCLE_INTERVAL) {
    currentMainScreen = (currentMainScreen + 1) % 4;
    lcd.clear();
    lastScreenCycleTime = millis();
    // Force all values to update on screen change
    resetDisplayTrackers();
  }

  switch(currentMenu) {
    case MAIN_SCREEN:
      updateMainScreen();
      break;
      
    case SET_TEMP:
      updateSetTempScreen();
      break;
      
    case SET_HUM:
      updateSetHumScreen();
      break;
      
    case SET_FREQ:
      updateSetFreqScreen();
      break;
      
    case SET_HGB:
      updateSetHGBScreen();
      break;
      
    case SET_OVERRIDE:
      updateSetOverrideScreen();
      break;
      
    default:
      // Fallback - should never happen
      lcd.clear();
      lcd.print("Invalid Menu");
      break;
  }
}
// ===================== MAIN SCREEN UPDATES =====================
void updateMainScreen() {
  switch(currentMainScreen) {
    case MAIN_SCREEN_1:
      updateScreen1(); // Environmental Data
      break;
    case MAIN_SCREEN_2:
      updateScreen2(); // System Status
      break;
    case MAIN_SCREEN_3:
      updateScreen3(); // Current Monitoring
      break;
    case MAIN_SCREEN_4:
      updateScreen4(); // CHW System Status
      break;
  }
}

void updateScreen1() {
  // Line 1: [ ENVIRONMENTAL DATA ]
  lcd.setCursor(0, 0);
  lcd.print(" ENVIRONMENTAL DATA ");
  
  // Line 2: Temperature and Humidity
  lcd.setCursor(0, 1);
  lcd.print("T:");
  
  if (sys.temperature != lastShownTemp || lastSensorErrorState != xyMd03SensorError) {
    lcd.setCursor(2, 1);
    if (xyMd03SensorError || isnan(sys.temperature)) {
      lcd.print("ERR      ");
    } else {
      if (sys.temperature < 10) lcd.print(" ");
      lcd.print(sys.temperature, 1);
      lcd.print("C  ");
    }
    lastShownTemp = sys.temperature;
    lastSensorErrorState = xyMd03SensorError;
  }

  lcd.setCursor(10, 1);
  lcd.print("H:");
  
  if (sys.humidity != lastShownHum || lastSensorErrorState != xyMd03SensorError) {
    lcd.setCursor(12, 1);
    if (xyMd03SensorError || isnan(sys.humidity)) {
      lcd.print("ERR   ");
    } else {
      if (sys.humidity < 10) lcd.print(" ");
      lcd.print(sys.humidity, 0);
      lcd.print("%  ");
    }
    lastShownHum = sys.humidity;
  }

  // Line 3: Setpoints
  lcd.setCursor(0, 2);
  lcd.print("SP:");
  
  float currentTempSP = useMasterOverride ? tempSetPoint : sys.tempSP;
  if (currentTempSP != lastShownTempSP) {
    lcd.setCursor(3, 2);
    lcd.print(currentTempSP, 1);
    lcd.print("C  ");
    lastShownTempSP = currentTempSP;
  }

  lcd.setCursor(10, 2);
  lcd.print("HSP:");
  
  float currentHumSP = useMasterOverride ? humSetPoint : sys.humSP;
  if (currentHumSP != lastShownHumSP) {
    lcd.setCursor(14, 2);
    lcd.print(currentHumSP, 0);
    lcd.print("%  ");
    lastShownHumSP = currentHumSP;
  }

  // Line 4: Mode and Status
  lcd.setCursor(0, 3);
  if (useMasterOverride != lastOverrideState) {
    lcd.print(useMasterOverride ? "MASTER" : "SLAVE ");
    lcd.setCursor(6, 3);
    lcd.print(slaveCommunicationError ? "*COM ERR" : "COM OK ");
    lastOverrideState = useMasterOverride;
    lastSlaveErrorState = slaveCommunicationError;
  }
  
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
  // Line 1: [ SYSTEM STATUS ]
  lcd.setCursor(0, 0);
  lcd.print("   SYSTEM STATUS   ");
  
  // Line 2: VFD and Blower Status
  lcd.setCursor(0, 1);
  lcd.print("VFD:");
  
  if (vfdFrequency != lastShownVFD) {
    lcd.setCursor(4, 1);
    if (vfdFrequency < 10) lcd.print(" ");
    lcd.print(vfdFrequency, 0);
    lcd.print("Hz ");
    lastShownVFD = vfdFrequency;
  }

  lcd.setCursor(10, 1);
  lcd.print("BLW:");
  
  if (sys.blowerRunning != lastBlowerState) {
    lcd.setCursor(14, 1);
    lcd.print(sys.blowerRunning ? "ON " : "OFF");
    lastBlowerState = sys.blowerRunning;
  }

  // Line 3: AC Compressors
  lcd.setCursor(0, 2);
  lcd.print("AC1:");
  
  if (sys.ac1State != lastAC1State) {
    lcd.setCursor(4, 2);
    lcd.print(sys.ac1State ? "ON " : "OFF");
    lastAC1State = sys.ac1State;
  }

  lcd.setCursor(10, 2);
  lcd.print("AC2:");
  
  if (sys.ac2State != lastAC2State) {
    lcd.setCursor(14, 2);
    lcd.print(sys.ac2State ? "ON " : "OFF");
    lastAC2State = sys.ac2State;
  }

  // Line 4: HGB and Errors
  lcd.setCursor(0, 3);
  lcd.print("HGB:");
  
  if (sys.hgbActive != lastHGBState) {
    lcd.setCursor(4, 3);
    lcd.print(sys.hgbActive ? "ACTIVE " : "INACTIVE");
    lastHGBState = sys.hgbActive;
  }

  lcd.setCursor(12, 3);
  lcd.print("ERR:");
  
  if (vfdCommunicationError != lastSlaveErrorState) {
    lcd.setCursor(16, 3);
    lcd.print(vfdCommunicationError ? "YES" : "NO ");
    lastSlaveErrorState = vfdCommunicationError;
  }
}

void updateScreen3() {
  // Line 1: [ CURRENT MONITORING ]
  lcd.setCursor(0, 0);
  lcd.print("  CURRENT MONITOR  ");
  
  // Line 2: Compressor Currents
  lcd.setCursor(0, 1);
  lcd.print("AC1:");
  lcd.print(sys.ac1Current, 1);
  lcd.print("A ");
  
  lcd.setCursor(10, 1);
  lcd.print("AC2:");
  lcd.print(sys.ac2Current, 1);
  lcd.print("A ");

  // Line 3: Heater Currents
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

  // Line 4: Motor Current and Status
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
  // Line 1: [ CHW SYSTEM STATUS ]
  lcd.setCursor(0, 0);
  lcd.print("  CHW SYSTEM STATUS ");
  
  // Line 2: CHW Temperatures
  lcd.setCursor(0, 1);
  lcd.print("IN:");
  
  if (sys.chwInletTemp != lastCHWInletTemp) {
    lcd.setCursor(3, 1);
    if (sys.chwInletTemp == -127.0) {
      lcd.print("ERR    ");
    } else {
      lcd.print(sys.chwInletTemp, 1);
      lcd.print("C   ");
    }
    lastCHWInletTemp = sys.chwInletTemp;
  }

  lcd.setCursor(10, 1);
  lcd.print("OUT:");
  
  if (sys.chwOutletTemp != lastCHWOutletTemp) {
    lcd.setCursor(14, 1);
    if (sys.chwOutletTemp == -127.0) {
      lcd.print("ERR    ");
    } else {
      lcd.print(sys.chwOutletTemp, 1);
      lcd.print("C   ");
    }
    lastCHWOutletTemp = sys.chwOutletTemp;
  }

  // Line 3: Delta-T and Valve Position
  lcd.setCursor(0, 2);
  lcd.print("DELTA-T:");
  
  if (chwDeltaT != lastCHWDeltaT) {
    lcd.setCursor(8, 2);
    if (sys.chwInletTemp == -127.0 || sys.chwOutletTemp == -127.0) {
      lcd.print("ERR    ");
    } else {
      lcd.print(chwDeltaT, 1);
      lcd.print("C    ");
    }
    lastCHWDeltaT = chwDeltaT;
  }

  lcd.setCursor(15, 2);
  lcd.print("V:");
  lcd.print(sys.chwValvePos, 0);
  lcd.print("%");

  // Line 4: System Mode and Additional Info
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

// ===================== MENU SCREEN UPDATES =====================
void updateSetTempScreen() {
  // Static display elements - only print once
  static bool initialized = false;
  if (!initialized) {
    lcd.clear();
    lcd.setCursor(3, 0);
    lcd.print("SET TEMPERATURE");
    lcd.setCursor(0, 2);
    lcd.print("Current: ");
    lcd.setCursor(0, 3);
    lcd.print("Setpoint: ");
    initialized = true;
  }

  // Dynamic values - update only if changed
  lcd.setCursor(9, 2);
  if (xyMd03SensorError || isnan(sys.temperature)) {
    lcd.print("ERR    ");
  } else {
    lcd.print(sys.temperature, 1);
    lcd.print("C    ");
  }

  lcd.setCursor(10, 3);
  lcd.print(tempSetPoint, 1);
  lcd.print("C    ");
}

void updateSetHumScreen() {
  static bool initialized = false;
  if (!initialized) {
    lcd.clear();
    lcd.setCursor(5, 0);
    lcd.print("SET HUMIDITY");
    lcd.setCursor(0, 2);
    lcd.print("Current: ");
    lcd.setCursor(0, 3);
    lcd.print("Setpoint: ");
    initialized = true;
  }

  lcd.setCursor(9, 2);
  if (xyMd03SensorError || isnan(sys.humidity)) {
    lcd.print("ERR    ");
  } else {
    lcd.print(sys.humidity, 0);
    lcd.print("%    ");
  }

  lcd.setCursor(10, 3);
  lcd.print(humSetPoint, 0);
  lcd.print("%    ");
}

void updateSetFreqScreen() {
  static bool initialized = false;
  if (!initialized) {
    lcd.clear();
    lcd.setCursor(4, 0);
    lcd.print("SET VFD FREQUENCY");
    lcd.setCursor(0, 2);
    lcd.print("Current Frequency:");
    initialized = true;
  }

  lcd.setCursor(0, 3);
  lcd.print("                ");
  lcd.setCursor(4, 3);
  lcd.print(vfdFrequency, 0);
  lcd.print(" Hz");
}

void updateSetHGBScreen() {
  static bool initialized = false;
  if (!initialized) {
    lcd.clear();
    lcd.setCursor(4, 0);
    lcd.print("SET HGB TIME");
    lcd.setCursor(0, 2);
    lcd.print("Current Duration:");
    initialized = true;
  }

  lcd.setCursor(0, 3);
  lcd.print("                ");
  lcd.setCursor(4, 3);
  lcd.print(hgbOnMs / 1000);
  lcd.print(" seconds");
}

void updateSetOverrideScreen() {
  static bool initialized = false;
  if (!initialized) {
    lcd.clear();
    lcd.setCursor(2, 0);
    lcd.print("MASTER OVERRIDE");
    lcd.setCursor(0, 2);
    lcd.print("Status: ");
    lcd.setCursor(0, 3);
    lcd.print("Comm: ");
    initialized = true;
  }

  lcd.setCursor(8, 2);
  if (useMasterOverride) {
    lcd.print("ENABLED     ");
  } else {
    lcd.print("DISABLED    ");
  }
  
  lcd.setCursor(6, 3);
  if (slaveCommunicationError) {
    lcd.print("ERROR - USING LOCAL");
  } else {
    lcd.print("OK - SYNC WITH SLAVE");
  }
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

// ===================== UTILITY FUNCTIONS =====================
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

  // Button pins with internal pullups
  pinMode(setButtonPin, INPUT_PULLUP);
  pinMode(upButtonPin, INPUT_PULLUP);
  pinMode(downButtonPin, INPUT_PULLUP);
  pinMode(enterButtonPin, INPUT_PULLUP);

  // Initialize Bounce objects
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

  // LCD is already initialized in setup()
}
void handleNightMode() {
  // Set night mode parameters
  if (!sys.nightModeInitialized) {
    // Set VFD to 30Hz for night mode
    setVFDFrequency(30.0);
    sys.nightModeInitialized = true;
  }
  
  // Ensure other systems are off
  digitalWrite(ac1Pin, HIGH);
  digitalWrite(ac2Pin, HIGH);
  digitalWrite(heaterRPin, HIGH);
  digitalWrite(heaterYPin, HIGH);
  digitalWrite(heaterBPin, HIGH);
  
  // Still control CHW valve
  controlCHWValve();
}

void handleNormalMode() {
  // Restore normal parameters if coming from night mode
  if (sys.nightModeInitialized) {
    // Reset VFD to default frequency (20Hz) when exiting night mode
    setVFDFrequency(20.0);
    sys.nightModeInitialized = false;
  }
  
  // Core control functions
  controlBlower();
  controlACUnits();
  controlHumidity();
  controlHGB();
  controlCHWValve();
}

void controlBlower() {
  // Simplified blower control - just ensure it's running
  if (!sys.blowerRunning) {
    digitalWrite(blowerRelayPin, LOW);
    delay(100); // Relay stabilization
    
    // Start VFD at current frequency
    startVFD();
  }
}

void blowerOn() {
  digitalWrite(blowerRelayPin, LOW);
  sys.blowerRunning = true;
  // Start VFD at current frequency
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
  // Always use master setpoints if override is enabled or slave communication failed
  if (slaveCommunicationError || useMasterOverride) {
    float effectiveTempSP = tempSetPoint;
    float tsp = useSetpointOffsets ? effectiveTempSP - 1.0 : effectiveTempSP;
    
    bool ac1CanStart = (millis() - sys.ac1OffTime) > compressorRestartDelayMs && !sys.ac1Fault;
    bool ac2CanStart = (millis() - sys.ac2OffTime) > compressorRestartDelayMs && !sys.ac2Fault;

    // AC1 Control - ONLY if not in fault state
    if (!sys.ac1Fault) {
      if (sys.temperature >= tsp + 0.6 && ac1CanStart) sys.ac1State = true;
      else if (sys.temperature <= tsp + 0.3) {
        sys.ac1State = false; 
        sys.ac1OffTime = millis();
      }
    }

    // AC2 Control - ONLY if not in fault state
    if (!sys.ac2Fault) {
      if (sys.temperature >= tsp + 0.9 && ac2CanStart) sys.ac2State = true;
      else if (sys.temperature <= tsp + 0.6) {
        sys.ac2State = false; 
        sys.ac2OffTime = millis();
      }
    }

    // Relay control
    digitalWrite(ac1Pin, !sys.ac1State);
    digitalWrite(ac2Pin, !sys.ac2State);
    return;
  }
  
  // Normal operation - Use slave setpoints
  float effectiveTempSP = sys.tempSP;
  float tsp = useSetpointOffsets ? effectiveTempSP - 1.0 : effectiveTempSP;
  
  bool ac1CanStart = (millis() - sys.ac1OffTime) > compressorRestartDelayMs && !sys.ac1Fault;
  bool ac2CanStart = (millis() - sys.ac2OffTime) > compressorRestartDelayMs && !sys.ac2Fault;

  // AC1 Control - ONLY if not in fault state
  if (!sys.ac1Fault) {
    if (sys.temperature > tsp + 0.6 && ac1CanStart) sys.ac1State = true;
    else if (sys.temperature <= tsp + 0.3) {
      sys.ac1State = false; 
      sys.ac1OffTime = millis();
    }
  }

  // AC2 Control - ONLY if not in fault state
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

  // Single HGB Control
  bool anyACRunning = sys.ac1State || sys.ac2State;
  
  if (anyACRunning && millis() >= sys.hgbLockoutUntil && !sys.hgbActive &&
      sys.temperature <= tsp + 0.3 && !sys.pressureAlarm) {
    eevOpen(50); // Open the valve
    sys.hgbActive = true;
    sys.hgbStartTime = millis();
  }

  if (sys.hgbActive && ((millis() - sys.hgbStartTime >= hgbOnMs) ||
                         sys.temperature >= tsp + 0.6 || !anyACRunning || sys.pressureAlarm)) {
    eevClose(50); // Close the valve
    sys.hgbActive = false;
    sys.hgbLockoutUntil = millis() + hgbRelockMs;
  }
}

void controlHumidity() {
  float effectiveHumSP = slaveCommunicationError ? humSetPoint : (useMasterOverride ? humSetPoint : sys.humSP);
  float effectiveTempSP = slaveCommunicationError ? tempSetPoint : (useMasterOverride ? tempSetPoint : sys.tempSP);
  
  float rsp = useSetpointOffsets ? effectiveHumSP - 5.0 : effectiveHumSP;
  float tsp = useSetpointOffsets ? effectiveTempSP - 1.0 : effectiveTempSP;

  // LTDMS-limited max PWM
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

  // Min-lock conditions
  bool forceMin = (sys.temperature >= tsp + 2.0) || (sys.humidity <= rsp + 3.0);
  int minPWM = damperMinPWM;
  int maxPWM = constrain(ltdmsMaxPWM, minPWM, 255);

  int pwmValue = forceMin ? minPWM : 
    constrain(map(sys.humidity*10, (rsp+3)*10, (rsp+10)*10, minPWM, maxPWM), minPWM, maxPWM);
  
  analogWrite(damperPWMPin, pwmValue);

  // Heater control with proper 3% hysteresis
  bool acOn = sys.ac1State || sys.ac2State;
  
  // Temperature override - turn ALL heaters OFF if temperature too high or AC off
  if (!acOn || sys.temperature >= tsp + 2.0) {
    digitalWrite(heaterRPin, HIGH);  // Relay OFF (active HIGH for pull-up)
    digitalWrite(heaterYPin, HIGH);  // Relay OFF
    digitalWrite(heaterBPin, HIGH);  // Relay OFF
    return;
  }

  // R Phase Heater Control: ON at rsp + 3%, OFF at rsp + 0% (3% hysteresis)
  if (sys.humidity >= rsp + 3.0) {
    digitalWrite(heaterRPin, LOW);   // Relay ON (active LOW)
  } else if (sys.humidity <= rsp + 0.0) {
    digitalWrite(heaterRPin, HIGH);  // Relay OFF
  }
  // Note: No else statement - maintains current state between thresholds

  // Y Phase Heater Control: ON at rsp + 6%, OFF at rsp + 3% (3% hysteresis)
  if (sys.humidity >= rsp + 6.0) {
    digitalWrite(heaterYPin, LOW);   // Relay ON (active LOW)
  } else if (sys.humidity <= rsp + 3.0) {
    digitalWrite(heaterYPin, HIGH);  // Relay OFF
  }

  // B Phase Heater Control: ON at rsp + 9%, OFF at rsp + 6% (3% hysteresis)
  if (sys.humidity >= rsp + 9.0) {
    digitalWrite(heaterBPin, LOW);   // Relay ON (active LOW)
  } else if (sys.humidity <= rsp + 6.0) {
    digitalWrite(heaterBPin, HIGH);  // Relay OFF
  }
}

void controlCHWValve() {
  // Use DS18B20 readings instead of analog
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

float readRefTempC(int pin) {
  // Map the new pin assignments
  int actualPin;
  if (pin == refrigerantTemp1Pin) actualPin = A14;
  else if (pin == refrigerantTemp2Pin) actualPin = A15;
  else actualPin = pin;
  
  int adc = analogRead(actualPin);
  return map(adc, 0, 1023, 50, -100) / 10.0;
}

void readSensors() {
  // Read local sensors regardless of communication status
  sys.velocity = map(analogRead(velPin), 0, 1023, 0, 100);
  sys.pressure = map(analogRead(pressurePin), 0, 1023, 0, 100);
  
  // Read current sensors
  readAllCurrents();
  
  // Read from XY-MD03 sensor only if slave communication has failed
  if (slaveCommunicationError && millis() - lastXYMD03ReadTime >= XY_MD03_READ_INTERVAL) {
    lastXYMD03ReadTime = millis();
    if (!readXYMD03Sensor()) {
      // No fallback sensor available
      Serial.println("XY-MD03 sensor read failed");
    }
  }
  
  // Handle NaN readings
  if (isnan(sys.temperature)) sys.temperature = -127;
  if (isnan(sys.humidity)) sys.humidity = -127;
  
  // Read CHW temperatures from DS18B20
  readCHWTempsDS18B20();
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
// Add this function before the processSlaveResponse function
bool verifyCRC(String message) {
    // Simple implementation - modify according to your actual CRC algorithm
    // This is just a placeholder that always returns true
    // Replace with your actual CRC verification logic
  
    // If your protocol includes a CRC at the end of the message in a specific format
    // you would extract it, calculate the CRC for the message part, and compare
    
    // For now, just return true to accept all messages
    return true;
}
void processSlaveResponse() {
  unsigned long startTime = millis();
  String response = "";
  
  // Wait for response with timeout
  while (millis() - startTime < 500) {
    if (slaveRS485.available()) {
      char c = slaveRS485.read();
      
  if (isprint(c) || c == '\n' || c == '\r') { // Allow control chars
    response += c;
}

// Add CRC check at the end:
  if (response.length() > 0) {
    if (!verifyCRC(response)) {
        Serial.println("CRC check failed - discarding message");
        response = "";
    }
}
    }
  }
  
  response.trim();
  
  if (response.length() == 0) {
    slaveCommunicationError = true;
    Serial.println("Slave: No valid response");
    return;
  }
  
  // Check if response contains garbage
  if (response.indexOf("?") != -1 || response.length() > 200) { // Increased length limit
    slaveCommunicationError = true;
    Serial.println("Slave: Garbage response received");
    return;
  }
  
  Serial.print("Slave RX: ");
  Serial.println(response);
  
  // Reset communication timer
  lastSlaveResponseTime = millis();
  slaveCommunicationError = false;
  
  // Check for FUMIGATION command (multiple formats)
  if (response.startsWith("FUMIGATION")) {
    processFumigationCommand(response);
    return;
  }
  
  // Check if this is an LED command
  if (response.startsWith("LED")) {
    Serial.println("LED command ignored by master");
    return;
  }
  
  // Parse all data fields with improved reliability
  parseSlaveData(response);
}
void processFumigationCommand(String response) {
  response.trim();
  
  Serial.print("Processing fumigation command: ");
  Serial.println(response);
  
  // Format 1: "FUMIGATION START 30" (with duration in minutes)
  if (response.startsWith("FUMIGATION START")) {
    int lastSpaceIndex = response.lastIndexOf(' ');
    if (lastSpaceIndex != -1) {
      String durationStr = response.substring(lastSpaceIndex + 1);
      unsigned long minutes = durationStr.toInt();
      
      if (minutes > 0 && minutes <= 360) { // Reasonable limit: 6 hours
        sys.fumigationMode = true;
        sys.fumigationStartTime = millis();
        sys.fumigationDuration = minutes * 60000UL; // Convert to milliseconds
        Serial.print("FUMIGATION MODE ACTIVATED for ");
        Serial.print(minutes);
        Serial.println(" minutes");
        
        // Set VFD to maximum speed for fumigation
        setVFDFrequency(50.0);
        return;
      } else {
        Serial.println("Invalid fumigation duration");
      }
    }
    return;
  }
  
  // Format 2: "FUMIGATION:ON" or "FUMIGATION:ON,TIME:25min"
  if (response.startsWith("FUMIGATION:ON")) {
    sys.fumigationMode = true;
    sys.fumigationStartTime = millis();
    
    // Extract remaining time if available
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
        // Default duration if not specified
        sys.fumigationDuration = 30 * 60000UL; // 30 minutes
        Serial.println("FUMIGATION MODE ACTIVATED for 30 minutes (default)");
      }
    } else {
      // Default duration
      sys.fumigationDuration = 30 * 60000UL;
      Serial.println("FUMIGATION MODE ACTIVATED for 30 minutes (default)");
    }
    
    setVFDFrequency(50.0);
    return;
  }
  
  // Format 3: "FUMIGATION:OFF" or "FUMIGATION STOP"
  if (response.startsWith("FUMIGATION:OFF") || response == "FUMIGATION STOP") {
    sys.fumigationMode = false;
    Serial.println("FUMIGATION MODE DEACTIVATED");
    
    // Restore normal VFD frequency
    setVFDFrequency(20.0);
    return;
  }
  
  // Format 4: Simple "FUMIGATION 1" or "FUMIGATION 0"
  if (response.startsWith("FUMIGATION")) {
    int spaceIndex = response.indexOf(' ');
    if (spaceIndex != -1) {
      String modeStr = response.substring(spaceIndex + 1);
      modeStr.trim();
      
      if (modeStr == "1" || modeStr.equalsIgnoreCase("ON")) {
        sys.fumigationMode = true;
        sys.fumigationStartTime = millis();
        sys.fumigationDuration = 30 * 60000UL; // Default 30 minutes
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
  
  // If we get here, it's an unknown format
  Serial.print("Unknown fumigation command format: ");
  Serial.println(response);
}

void parseSlaveData(String response) {
  // Store original values for comparison
  float oldTemp = sys.temperature;
  float oldHum = sys.humidity;
  float oldTempSP = sys.tempSP;
  float oldHumSP = sys.humSP;
  int oldNightMode = sys.nightModeSlave;
  
  // Parse each field with better error handling
  parseField(response, "TSP:", sys.tempSP, 15.0, 35.0);
  parseField(response, "HSP:", sys.humSP, 30.0, 80.0);
  parseField(response, "SLAVE_TEMP:", sys.temperature, -40.0, 80.0);
  parseField(response, "SLAVE_HUM:", sys.humidity, 0.0, 100.0);
  
  // Parse night mode (special handling for 0/1)
  int nightModeValue = 0;
  if (parseField(response, "NIGHT:", nightModeValue, 0, 1)) {
    sys.nightModeSlave = nightModeValue;
  }
  
  // Debug output to show what was parsed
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
  
  // Optional: Print if values changed
  if (sys.temperature != oldTemp || sys.humidity != oldHum) {
    Serial.print("Sensor values updated");
  }
  if (sys.tempSP != oldTempSP || sys.humSP != oldHumSP) {
    Serial.print("Setpoints updated");
  }
  if (sys.nightModeSlave != oldNightMode) {
    Serial.print("Night mode changed");
  }
}

// Helper function to parse key-value fields with validation
bool parseField(String response, String key, float &value, float minVal, float maxVal) {
  if (response.indexOf(key) != -1) {
    int start = response.indexOf(key) + key.length();
    int end = response.indexOf(',', start);
    if (end == -1) end = response.length();
    
    String valueStr = response.substring(start, end);
    valueStr.trim();
    
    float newValue = valueStr.toFloat();
    
    // Validate the value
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

// Overload for integer values
bool parseField(String response, String key, int &value, int minVal, int maxVal) {
  if (response.indexOf(key) != -1) {
    int start = response.indexOf(key) + key.length();
    int end = response.indexOf(',', start);
    if (end == -1) end = response.length();
    
    String valueStr = response.substring(start, end);
    valueStr.trim();
    
    int newValue = valueStr.toInt();
    
    // Validate the value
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
  
  // Try to communicate with slave first (highest priority)
  if (millis() - lastSlaveComm >= 5000) {
    lastSlaveComm = millis();
    
    // Brief delay to ensure no sensor read is in progress
    delay(200);
    
    sendRS485ToSlave("STATUS");
    processSlaveResponse();
    
    // Handle communication errors
    if (slaveCommunicationError) {
      if (millis() - lastRecoveryAttempt > 15000) {
        Serial.println("Attempting slave communication recovery...");
        sendRS485ToSlave("PING");
        lastRecoveryAttempt = millis();
      }
      
      if (!wasInErrorState) {
        Serial.println("Slave communication lost - using XY-MD03 sensor");
        useMasterOverride = true;  // Enable master override when slave fails
        wasInErrorState = true;
        
        // Immediately try to read from XY-MD03 as fallback
        if (readXYMD03Sensor()) {
          Serial.println("Fallback to XY-MD03 successful");
        }
      }
    }
    else if (wasInErrorState) {
      Serial.println("Slave communication restored");
      useMasterOverride = false;  // Disable master override when slave is back
      wasInErrorState = false;
    }
  }
  
  // Read XY-MD03 sensor only if slave communication has failed
  if (slaveCommunicationError && millis() - lastXYMD03ReadTime >= XY_MD03_READ_INTERVAL) {
    lastXYMD03ReadTime = millis();
    if (readXYMD03Sensor()) {
      // Update successful, but keep slaveCommunicationError flag until slave responds
      Serial.println("Using XY-MD03 sensor data due to slave communication error");
    } else {
      Serial.println("XY-MD03 sensor also failed!");
    }
  }
}

// ===================== SERIAL COMMAND HANDLER =====================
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
      Serial.print("VFD Running: "); Serial.println(sys.blowerRunning ? "YES" : "NO");
      Serial.print("AC1: "); Serial.println(sys.ac1State ? "ON" : "OFF");
      Serial.print("AC2: "); Serial.println(sys.ac2State ? "ON" : "OFF");
      Serial.print("Night Mode: "); Serial.println(sys.nightMode ? "ON" : "OFF");
      Serial.print("Master Override: "); Serial.println(useMasterOverride ? "ON" : "OFF");
      Serial.print("Sensor: "); Serial.println(xyMd03SensorError ? "ERROR" : "XY-MD03");
      Serial.print("VFD Comm Error: "); Serial.println(vfdCommunicationError ? "YES" : "NO");
      
      // Force status check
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
    else if (command == "CALIBRATE") {
      calibrateCurrentSensors();
    }
    else {
      Serial.println("Unknown command. Available: STATUS, RESET, SETFREQ, STOP, START, VFDSTATUS, VFD_RESET, CALIBRATE");
    }
  }
}

// ===================== SYSTEM RESET FUNCTION =====================
void resetSystemState() {
  // Reset all outputs to safe state
  digitalWrite(ac1Pin, HIGH);
  digitalWrite(ac2Pin, HIGH);
  digitalWrite(heaterRPin, HIGH);
  digitalWrite(heaterYPin, HIGH);
  digitalWrite(heaterBPin, HIGH);
  digitalWrite(compressorPin, HIGH);
  
  // Stop VFD
  stopVFD();
  digitalWrite(blowerRelayPin, HIGH);
  
  // Reset system state variables
  sys.ac1State = false;
  sys.ac2State = false;
  sys.blowerRunning = false;
  sys.hgbActive = false;
  sys.pressureAlarm = false;
  sys.fireAlarm = false;
  sys.compressorFault = false;
  sys.motorFault = false;
  sys.nightModeInitialized = false;
  
  // Reset timing variables
  sys.ac1OffTime = millis();
  sys.ac2OffTime = millis();
  sys.hgbLockoutUntil = 0;
  
  // Reset VFD to default frequency
  setVFDFrequency(20.0);
  
  Serial.println("System state reset to defaults");
}

// ===================== DEBUG FUNCTIONS =====================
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

// ===================== CURRENT SENSING FUNCTIONS =====================
float readCurrent(int pin, float calibration) {
  // Read analog value (0-1023)
  int rawValue = analogRead(pin);
  
  // Convert to voltage (0-5V)
  float voltage = (rawValue / 1023.0) * 5.0;
  
  // Convert voltage to current (SCT-013 30A/1V: 1V = 30A)
  // Note: SCT-013 typically outputs 0-1V for 0-30A
  float current = voltage * calibration;
  
  return current;
}

void readAllCurrents() {
  // Read all current sensors
  sys.ac1Current = readCurrent(ac1CurrentPin, AC_CURRENT_CALIBRATION);
  sys.ac2Current = readCurrent(ac2CurrentPin, AC_CURRENT_CALIBRATION);
  sys.heaterRCurrent = readCurrent(heaterRCurrentPin, HEATER_CURRENT_CALIBRATION);
  sys.heaterYCurrent = readCurrent(heaterYCurrentPin, HEATER_CURRENT_CALIBRATION);
  sys.heaterBCurrent = readCurrent(heaterBCurrentPin, HEATER_CURRENT_CALIBRATION);
  sys.motorCurrent = readCurrent(motorCurrentPin, MOTOR_CURRENT_CALIBRATION);
  
  // Check for faults
  checkCurrentFaults();
}

void checkCurrentFaults() {
  // Check compressor currents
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
  
  // Check heater currents
  if (sys.heaterRCurrent > HEATER_CURRENT_MAX && digitalRead(heaterRPin) == LOW) {
    Serial.print("Heater R Overcurrent: "); Serial.print(sys.heaterRCurrent); Serial.println("A");
    digitalWrite(heaterRPin, HIGH); // Turn off heater
  }
  
  if (sys.heaterYCurrent > HEATER_CURRENT_MAX && digitalRead(heaterYPin) == LOW) {
    Serial.print("Heater Y Overcurrent: "); Serial.print(sys.heaterYCurrent); Serial.println("A");
    digitalWrite(heaterYPin, HIGH); // Turn off heater
  }
  
  if (sys.heaterBCurrent > HEATER_CURRENT_MAX && digitalRead(heaterBPin) == LOW) {
    Serial.print("Heater B Overcurrent: "); Serial.print(sys.heaterBCurrent); Serial.println("A");
    digitalWrite(heaterBPin, HIGH); // Turn off heater
  }
  
  // Check motor current
  if (sys.motorCurrent > MOTOR_CURRENT_MAX && sys.blowerRunning) {
    Serial.print("Motor Overcurrent: "); Serial.print(sys.motorCurrent); Serial.println("A");
    sys.motorFault = true;
  }
}

void calibrateCurrentSensors() {
   Serial.println("=== CURRENT SENSOR CALIBRATION ===");
    Serial.println("Make sure all loads are OFF, then press any key...");
    
    // Add timeout to prevent infinite blocking
    unsigned long startTime = millis();
    while (!Serial.available() && (millis() - startTime < 30000)) {
        delay(100);
    }
    
    if (Serial.available()) {
        Serial.read();  // Clear buffer
  
  // Read baseline values
  float ac1Base = readCurrent(ac1CurrentPin, 1.0);
  float ac2Base = readCurrent(ac2CurrentPin, 1.0);
  float heaterRBase = readCurrent(heaterRCurrentPin, 1.0);
  float heaterYBase = readCurrent(heaterYCurrentPin, 1.0);
  float heaterBBase = readCurrent(heaterBCurrentPin, 1.0);
  float motorBase = readCurrent(motorCurrentPin, 1.0);
  
  Serial.println("Baseline readings (should be close to 0):");
  Serial.print("AC1: "); Serial.println(ac1Base);
  Serial.print("AC2: "); Serial.println(ac2Base);
  Serial.print("Heater R: "); Serial.println(heaterRBase);
  Serial.print("Heater Y: "); Serial.println(heaterYBase);
  Serial.print("Heater B: "); Serial.println(heaterBBase);
  Serial.print("Motor: "); Serial.println(motorBase);
}else {
        Serial.println("Calibration timeout - no key pressed");
    }
}

// ===================== ULN2003 STEPPER CONTROL FUNCTIONS =====================

// Full-step sequence for ULN2003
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
  delay(3); // Adjust for your motor's speed requirements
}

// Single step in specified direction
void step(bool direction) {
  static int currentStep = 0;
  
  if (direction) {
    currentStep = (currentStep + 1) % 4;
  } else {
    currentStep = (currentStep - 1 + 4) % 4;
  }
  
  stepMotor(currentStep);
}

// HGB Open
void eevOpen(int steps) {
  for (int i = 0; i < steps; i++) {
    step(true); // Clockwise
    valvePosition++;
    if (valvePosition >= MAX_STEPS) break;
  }
}

// HGB Close
void eevClose(int steps) {
  for (int i = 0; i < steps; i++) {
    step(false); // Counter-clockwise
    valvePosition--;
    if (valvePosition <= 0) break;
  }
}
// ===================== DS18B20 SENSOR MANAGEMENT =====================
// Add these with your other function declarations
void printSensorAssignments();
void printAddress(DeviceAddress deviceAddress);
bool isAddressValid(DeviceAddress addr);
void manualSensorAssignment(DeviceAddress foundAddresses[], int foundCount);
void autoAssignSensorsByTemperature(DeviceAddress foundAddresses[], int foundCount);
void findDS18B20Sensors() {
  Serial.println("=== DS18B20 SENSOR IDENTIFICATION ===");
  
  // First, try to load existing assignments from EEPROM
  if (loadSensorAssignmentsFromEEPROM()) {
    Serial.println("Loaded sensor assignments from EEPROM");
    
    // Verify that the assigned sensors are still present
    if (verifySensorAssignments()) {
      Serial.println("All assigned sensors are present - using saved assignments");
      printSensorAssignments();
      return; // We're done!
    } else {
      Serial.println("Some assigned sensors are missing - need to reassign");
    }
  }
  
  // If we get here, we need to detect and assign sensors
  sensors_CHW.begin();
  numberOfSensors = sensors_CHW.getDeviceCount();
  Serial.print("Found ");
  Serial.print(numberOfSensors);
  Serial.println(" temperature sensors");
  
  if (numberOfSensors == 0) {
    Serial.println("ERROR: No DS18B20 sensors found!");
    return;
  }
  
  // Reset all assignments
  memset(chwInletAddr, 0, 8);
  memset(chwOutletAddr, 0, 8);
  memset(coilInletAddr, 0, 8);
  memset(coilOutletAddr, 0, 8);
  
  // Array to store all found addresses
  DeviceAddress foundAddresses[4];
  int foundCount = 0;
  
  // Discover all sensors
  byte addr[8];
  for (int i = 0; i < numberOfSensors && foundCount < 4; i++) {
    if (sensors_CHW.getAddress(addr, i)) {
      memcpy(foundAddresses[foundCount], addr, 8);
      foundCount++;
    }
  }
  
  // Assign sensors
  if (foundCount == 4) {
    Serial.println("4 sensors found - starting manual assignment");
    manualSensorAssignment(foundAddresses, foundCount);
  } else {
    Serial.println("Using automatic temperature-based assignment");
    autoAssignSensorsByTemperature(foundAddresses, foundCount);
  }
  
  // Save assignments to EEPROM
  saveSensorAssignmentsToEEPROM();
  printSensorAssignments();
}
// ===================== DS18B20 SENSOR PRINTING FUNCTION =====================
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

// Helper function to print a sensor address
void printAddress(DeviceAddress deviceAddress) {
  for (uint8_t i = 0; i < 8; i++) {
    if (deviceAddress[i] < 16) Serial.print("0");
    Serial.print(deviceAddress[i], HEX);
  }
}

// Helper function to check if an address is valid (not all zeros)
bool isAddressValid(DeviceAddress addr) {
  for (int i = 0; i < 8; i++) {
    if (addr[i] != 0) return true;
  }
  return false;
}
// Add these function declarations (they're called but not defined in your code)
void manualSensorAssignment(DeviceAddress foundAddresses[], int foundCount);
void autoAssignSensorsByTemperature(DeviceAddress foundAddresses[], int foundCount);

// Add placeholder implementations for now (you can fill these in later)
void manualSensorAssignment(DeviceAddress foundAddresses[], int foundCount) {
  Serial.println("Manual sensor assignment not yet implemented");
  // For now, just assign in order
  if (foundCount >= 1) memcpy(chwInletAddr, foundAddresses[0], 8);
  if (foundCount >= 2) memcpy(chwOutletAddr, foundAddresses[1], 8);
  if (foundCount >= 3) memcpy(coilInletAddr, foundAddresses[2], 8);
  if (foundCount >= 4) memcpy(coilOutletAddr, foundAddresses[3], 8);
}

void autoAssignSensorsByTemperature(DeviceAddress foundAddresses[], int foundCount) {
  Serial.println("Auto sensor assignment by temperature not yet implemented");
  // For now, just assign in order
  if (foundCount >= 1) memcpy(chwInletAddr, foundAddresses[0], 8);
  if (foundCount >= 2) memcpy(chwOutletAddr, foundAddresses[1], 8);
  if (foundCount >= 3) memcpy(coilInletAddr, foundAddresses[2], 8);
  if (foundCount >= 4) memcpy(coilOutletAddr, foundAddresses[3], 8);
}
// Load sensor assignments from EEPROM
bool loadSensorAssignmentsFromEEPROM() {
  // Check if EEPROM has valid sensor data
  uint16_t magic;
  EEPROM.get(eeAddr.SENSOR_MAGIC, magic);
  if (magic != SENSOR_MAGIC_VALUE) {
    Serial.println("No valid sensor assignments found in EEPROM");
    return false;
  }
  
  // Load the addresses
  for (int i = 0; i < 8; i++) {
    chwInletAddr[i] = EEPROM.read(eeAddr.CHW_INLET_ADDR + i);
    chwOutletAddr[i] = EEPROM.read(eeAddr.CHW_OUTLET_ADDR + i);
    coilInletAddr[i] = EEPROM.read(eeAddr.COIL_INLET_ADDR + i);
    coilOutletAddr[i] = EEPROM.read(eeAddr.COIL_OUTLET_ADDR + i);
  }
  
  return true;
}

// Save sensor assignments to EEPROM
void saveSensorAssignmentsToEEPROM() {
  // Save the addresses
  for (int i = 0; i < 8; i++) {
    EEPROM.update(eeAddr.CHW_INLET_ADDR + i, chwInletAddr[i]);
    EEPROM.update(eeAddr.CHW_OUTLET_ADDR + i, chwOutletAddr[i]);
    EEPROM.update(eeAddr.COIL_INLET_ADDR + i, coilInletAddr[i]);
    EEPROM.update(eeAddr.COIL_OUTLET_ADDR + i, coilOutletAddr[i]);
  }
  
  // Mark EEPROM as having valid sensor data
  EEPROM.put(eeAddr.SENSOR_MAGIC, SENSOR_MAGIC_VALUE);
  Serial.println("Sensor assignments saved to EEPROM");
}

// Verify that all assigned sensors are still present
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
  
  return (presentCount == 4); // Return true only if ALL sensors are present
}

// Check if a sensor needs to be reassigned (e.g., if it's missing)
bool needsReassignment() {
  sensors_CHW.begin();
  
  bool needsReassign = false;
  
  if (isAddressValid(chwInletAddr) && !sensors_CHW.isConnected(chwInletAddr)) {
    Serial.println("Chiller Inlet sensor missing - needs reassignment");
    needsReassign = true;
  }
  if (isAddressValid(chwOutletAddr) && !sensors_CHW.isConnected(chwOutletAddr)) {
    Serial.println("Chiller Outlet sensor missing - needs reassignment");
    needsReassign = true;
  }
  if (isAddressValid(coilInletAddr) && !sensors_CHW.isConnected(coilInletAddr)) {
    Serial.println("Coil Inlet sensor missing - needs reassignment");
    needsReassign = true;
  }
  if (isAddressValid(coilOutletAddr) && !sensors_CHW.isConnected(coilOutletAddr)) {
    Serial.println("Coil Outlet sensor missing - needs reassignment");
    needsReassign = true;
  }
  
  return needsReassign;
}

void readCHWTempsDS18B20() {
  sensors_CHW.requestTemperatures(); // Send command to all sensors

  // Read temperatures using the assigned addresses
  // Use -127.0 as an obvious error value if a sensor is not found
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

  // Calculate Delta-T across the chiller
  chwDeltaT = sys.chwOutletTemp - sys.chwInletTemp;

  // Optional: Print to Serial for debugging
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
    // Reset manual flag after 30 seconds of inactivity
    if (sys.vfdFrequencyManuallySet && (currentMillis - sys.lastManualFrequencySet > 30000)) {
      sys.vfdFrequencyManuallySet = false;
      Serial.println("Manual frequency control timeout, returning to auto");
    }
    lastCheck = currentMillis;
  }
}
void handleFumigationMode() {
  if (!sys.fumigationMode) return;
  
  // Check if fumigation time has elapsed
  unsigned long elapsed = millis() - sys.fumigationStartTime;
  if (elapsed >= sys.fumigationDuration) {
    // Time is up, stop fumigation
    sys.fumigationMode = false;
    // Reset VFD to normal frequency
    setVFDFrequency(20.0);
    Serial.println("Fumigation time elapsed, returning to normal mode");
    return; // No need to do the rest
  }
  
  // Calculate remaining time for display
  sys.fumigationRemaining = (sys.fumigationDuration - elapsed) / 1000; // in seconds
  
  // Set blower to maximum speed using VFD at high frequency
  if (!sys.blowerRunning) {
    // Ensure VFD is set to high speed (50 Hz)
    setVFDFrequency(50.0);  // Set to maximum frequency
    startVFD();             // Start the VFD
    
    // Still need to activate the blower relay for power
    digitalWrite(blowerRelayPin, LOW);
    sys.blowerRunning = true;
    
    Serial.println("Fumigation: Blower started at max speed (50 Hz)");
  }
  
  // NEW: Maintain VFD frequency at 50Hz every 5 seconds during fumigation
  static unsigned long lastVFDSetTime = 0;
  if (millis() - lastVFDSetTime >= 5000) {  // Check every 5 seconds
    setVFDFrequency(50.0);
    lastVFDSetTime = millis();
    Serial.println("Fumigation: VFD frequency set to 50Hz (refresh)");
  }
  
  // Turn off ALL other equipment
  digitalWrite(ac1Pin, HIGH);      // AC1 OFF
  digitalWrite(ac2Pin, HIGH);      // AC2 OFF
  digitalWrite(heaterRPin, HIGH);  // Heater R OFF
  digitalWrite(heaterYPin, HIGH);  // Heater Y OFF
  digitalWrite(heaterBPin, HIGH);  // Heater B OFF
  digitalWrite(compressorPin, HIGH); // Compressor OFF
  
  // Close HGB valve
  if (sys.hgbActive) {
    eevClose(50);
    sys.hgbActive = false;
    Serial.println("Fumigation: HGB closed");
  }
  
  // Close CHW valve
  if (sys.chwValvePos > 0) {
    sys.chwValvePos = 0;
    analogWrite(chwValvePWMPin, 0);
    Serial.println("Fumigation: CHW valve closed");
  }
  
  // Close damper (minimum position)
  analogWrite(damperPWMPin, damperMinPWM);
}
// Helper function to get fumigation remaining minutes
unsigned long getFumigationRemainingMinutes() {
  if (!sys.fumigationMode) return 0;
  unsigned long remainingMs = sys.fumigationDuration - (millis() - sys.fumigationStartTime);
  return remainingMs / 60000; // Convert to minutes
}

// Helper function to get fumigation remaining seconds
unsigned long getFumigationRemainingSeconds() {
  if (!sys.fumigationMode) return 0;
  unsigned long remainingMs = sys.fumigationDuration - (millis() - sys.fumigationStartTime);
  return (remainingMs / 1000) % 60; // Get seconds part
} // ===================== BASIC EEPROM FUNCTIONS =====================
void initEEPROM() {
  // No EEPROM.begin() needed for AVR Arduino
  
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
  // Set default values in memory
  tempSetPoint = 22.0;
  humSetPoint = 55.0;
  vfdFrequency = 20.0;
  hgbOnMs = 30000;
  
  // Save to EEPROM
  saveAllParameters();
  Serial.println("EEPROM: Default values set");
}

void loadSavedParameters() {
  // Load from EEPROM to memory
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
  // Save current memory values to EEPROM
  EEPROM.put(eeAddr.TEMP_SETPOINT, tempSetPoint);
  EEPROM.put(eeAddr.HUM_SETPOINT, humSetPoint);
  EEPROM.put(eeAddr.VFD_FREQUENCY, vfdFrequency);
  EEPROM.put(eeAddr.HGB_ON_TIME, hgbOnMs);
  markEEPROMValid();
  
  Serial.println("EEPROM: All parameters saved");
}