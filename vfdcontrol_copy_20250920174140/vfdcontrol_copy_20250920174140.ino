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

#include <Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <SoftwareSerial.h>
#include <ModbusMaster.h>
#include <PID_v1.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Bounce2.h>

// ===== ULN2003 Stepper Control Pins (for 5-wire unipolar stepper) =====
#define IN1_PIN  26 
#define IN2_PIN  27
#define IN3_PIN  28
#define IN4_PIN  29

// ===================== DISPLAY CONFIGURATION =====================
#define MAIN_SCREEN_1 0
#define MAIN_SCREEN_2 1
#define MAIN_SCREEN_3 2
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
const float AC_CURRENT_MAX = 20.0;
const float HEATER_CURRENT_MAX = 15.0;
const float MOTOR_CURRENT_MAX = 25.0;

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
// Using I2C LCD at address 0x27, 16x2
LiquidCrystal_I2C lcd(0x27, 16, 2);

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
unsigned long compressorRestartDelayMs = 10000;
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
  
  // Initialize VFD and start at 20Hz
  // initializeVFD(); // Comment this out for now
  setVFDFrequency(20.0);
  startVFD();
  
  blowerOn();
  
  findDS18B20Sensors();
  
  chwPID.SetMode(AUTOMATIC);
  
  lastSlaveResponseTime = millis();
   
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.print("HVAC Controller");
  lcd.setCursor(0,1);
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

// Process button state machine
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
      currentMainScreen = (currentMainScreen + 1) % 3;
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
    case MAIN_SCREEN: currentMenu = SET_TEMP; break;
    case SET_TEMP:    currentMenu = SET_HUM; break;
    case SET_HUM:     currentMenu = SET_FREQ; break;
    case SET_FREQ:    currentMenu = SET_HGB; break;
    case SET_HGB:     currentMenu = SET_OVERRIDE; break;
    case SET_OVERRIDE: currentMenu = MAIN_SCREEN; break;
  }
}

void adjustSetting(int direction) {
  switch(currentMenu) {
    case SET_TEMP:
      tempSetPoint = constrain(tempSetPoint + (0.1 * direction), 18.0, 30.0);
      useMasterOverride = true;
      break;
      
    case SET_HUM:
      humSetPoint = constrain(humSetPoint + direction, 30, 80);
      useMasterOverride = true;
      break;
      
    case SET_FREQ:
      vfdFrequency = constrain(vfdFrequency + direction, 20, 50);
      sys.vfdFrequencyManuallySet = true;
      sys.lastManualFrequencySet = millis();
      setVFDFrequency(vfdFrequency);
      break;
      
    case SET_HGB:
      hgbOnMs = constrain(hgbOnMs + (5000 * direction), 10000, 180000);
      break;
      
    case SET_OVERRIDE:
      useMasterOverride = !useMasterOverride;
      break;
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
    currentMainScreen = (currentMainScreen + 1) % 3;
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
  }
}
void updateScreen1() {
  // Line 1: [T:22.5C H:45%]
  lcd.setCursor(0, 0);
  lcd.print("T:");
  
  if (sys.temperature != lastShownTemp || lastSensorErrorState != xyMd03SensorError) {
    lcd.setCursor(2, 0);
    if (xyMd03SensorError || isnan(sys.temperature)) {
      lcd.print("ERR   ");
    } else {
      if (sys.temperature < 10) lcd.print(" ");
      lcd.print(sys.temperature, 1);
      lcd.print("C ");
    }
    lastShownTemp = sys.temperature;
    lastSensorErrorState = xyMd03SensorError;
  }

  // Fumigation mode indicator with time
  lcd.setCursor(9, 0);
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
    lcd.print("H:");
    
    if (sys.humidity != lastShownHum || lastSensorErrorState != xyMd03SensorError) {
      lcd.setCursor(11, 0);
      if (xyMd03SensorError || isnan(sys.humidity)) {
        lcd.print("ERR  ");
      } else {
        if (sys.humidity < 10) lcd.print(" ");
        lcd.print(sys.humidity, 0);
        lcd.print("% ");
      }
      lastShownHum = sys.humidity;
    }
  }

  // Line 2: [M T:22.0 H:50%] or [S*T:22.0 H:50%] if slave error
  lcd.setCursor(0, 1);
  
  if (useMasterOverride != lastOverrideState || slaveCommunicationError != lastSlaveErrorState) {
    lcd.setCursor(0, 1);
    if (useMasterOverride) {
      lcd.print("M");
    } else {
      lcd.print("S");
    }
    
    // Add error indicator if slave is down but we're trying to use it
    if (!useMasterOverride && slaveCommunicationError) {
      lcd.print("*");
    } else {
      lcd.print(" ");
    }
    lastOverrideState = useMasterOverride;
    lastSlaveErrorState = slaveCommunicationError;
  }

  lcd.setCursor(2, 1);
  lcd.print("T:");

  float currentTempSP = useMasterOverride ? tempSetPoint : sys.tempSP;
  if (currentTempSP != lastShownTempSP) {
    lcd.setCursor(4, 1);
    lcd.print(currentTempSP, 1);
    lcd.print("C ");
    lastShownTempSP = currentTempSP;
  }

  lcd.setCursor(10, 1);
  lcd.print("H:");

  float currentHumSP = useMasterOverride ? humSetPoint : sys.humSP;
  if (currentHumSP != lastShownHumSP) {
    lcd.setCursor(12, 1);
    lcd.print(currentHumSP, 0);
    lcd.print("% ");
    lastShownHumSP = currentHumSP;
  }
    
  // Add night mode indicator at bottom right (position 15)
  lcd.setCursor(15, 1);
  lcd.print(sys.nightModeSlave ? "N" : " ");
}

// Modified updateScreen2 to show fumigation time
void updateScreen2() {
  // Line 1: [VFD:45Hz HGB:OFF]
  lcd.setCursor(0, 0);
  lcd.print("VFD:");
  
  if (vfdFrequency != lastShownVFD) {
    lcd.setCursor(4, 0);
    if (vfdFrequency < 10) lcd.print(" ");
    lcd.print(vfdFrequency, 0);
    lcd.print("Hz");
    lastShownVFD = vfdFrequency;
  }

  lcd.setCursor(9, 0);
  lcd.print("HGB:");

  if (sys.hgbActive != lastHGBState) {
    lcd.setCursor(13, 0);
    lcd.print(sys.hgbActive ? "ON " : "OFF");
    lastHGBState = sys.hgbActive;
  }

  // Line 2: [RUN:YES/NO ERR:NO]
  lcd.setCursor(0, 1);
  lcd.print("RUN:");
  
  if (sys.blowerRunning != lastBlowerState) {
    lcd.setCursor(4, 1);
    lcd.print(sys.blowerRunning ? "YES" : "NO ");
    lastBlowerState = sys.blowerRunning;
  }

  lcd.setCursor(8, 1);
  lcd.print("ERR:");

  if (vfdCommunicationError != lastSlaveErrorState) {
    lcd.setCursor(12, 1);
    lcd.print(vfdCommunicationError ? "YES" : "NO ");
    lastSlaveErrorState = vfdCommunicationError;
  }
    
  // Fumigation mode indicator with time
  if (sys.fumigationMode) {
    lcd.setCursor(0, 1);
    lcd.print("FUMIGATING      ");
    
    unsigned long minutes = getFumigationRemainingMinutes();
    unsigned long seconds = getFumigationRemainingSeconds();
    
    lcd.setCursor(12, 1);
    if (minutes < 10) lcd.print("0");
    lcd.print(minutes);
    lcd.print(":");
    if (seconds < 10) lcd.print("0");
    lcd.print(seconds);
  } else {
    // Add night mode indicator at bottom right (position 15)
    lcd.setCursor(15, 1);
    lcd.print(sys.nightModeSlave ? "N" : " ");
  }
}

// Modified updateScreen3 to show fumigation time
void updateScreen3() {
  // Line 1: [BLW:ON CHW:75%]
  lcd.setCursor(0, 0);
  lcd.print("BLW:");
  
  if (sys.blowerRunning != lastBlowerState) {
    lcd.setCursor(4, 0);
    lcd.print(sys.blowerRunning ? "ON " : "OFF");
    lastBlowerState = sys.blowerRunning;
  }

  lcd.setCursor(8, 0);
  lcd.print("CHW:");

  if (sys.chwValvePos != lastCHWValvePos) {
    lcd.setCursor(12, 0);
    if (sys.chwValvePos < 10) lcd.print(" ");
    if (sys.chwValvePos < 100) lcd.print(" ");
    lcd.print(sys.chwValvePos, 0);
    lcd.print("%");
    lastCHWValvePos = sys.chwValvePos;
  }

  // Fumigation mode indicator with time
  if (sys.fumigationMode) {
    lcd.setCursor(0, 1);
    lcd.print("TIME LEFT:      ");
    
    unsigned long minutes = getFumigationRemainingMinutes();
    unsigned long seconds = getFumigationRemainingSeconds();
    
    lcd.setCursor(11, 1);
    if (minutes < 10) lcd.print("0");
    lcd.print(minutes);
    lcd.print(":");
    if (seconds < 10) lcd.print("0");
    lcd.print(seconds);
  } else {
    // Line 2: [I-AC:12.3A] - Show highest compressor current
    lcd.setCursor(0, 1);
    float maxCurrent = max(sys.ac1Current, sys.ac2Current);
    lcd.print("I-AC:");
    if (maxCurrent < 10.0) lcd.print(" ");
    lcd.print(maxCurrent, 1);
    lcd.print("A ");
      
    // Add night mode indicator at bottom right (position 15)
    lcd.setCursor(15, 1);
    lcd.print(sys.nightModeSlave ? "N" : " ");
  }
}

// ===================== MENU SCREEN UPDATES =====================
void updateSetTempScreen() {
  // Static display elements - only print once
  static bool initialized = false;
  if (!initialized) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Set Temperature:");
    initialized = true;
  }

  // Dynamic values - update only if changed
  lcd.setCursor(0, 1);
  lcd.print("                "); // Clear line
  lcd.setCursor(0, 1);
  lcd.print(tempSetPoint, 1);
  lcd.print("C Curr:");
  lcd.print(sys.temperature, 1);
  lcd.print("C");
    
  // Add night mode indicator at bottom right (position 15)
  lcd.setCursor(15, 1);
  lcd.print(sys.nightModeSlave ? "N" : " ");
}

void updateSetHumScreen() {
  static bool initialized = false;
  if (!initialized) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Set Humidity:");
    initialized = true;
  }

  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);
  lcd.print(humSetPoint, 0);
  lcd.print("% Curr:");
  lcd.print(sys.humidity, 0);
  lcd.print("%");
}

void updateSetFreqScreen() {
  static bool initialized = false;
  if (!initialized) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Set VFD Frequency:");
    initialized = true;
  }

  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);
  lcd.print(vfdFrequency, 0);
  lcd.print(" Hz");
}

void updateSetHGBScreen() {
  static bool initialized = false;
  if (!initialized) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Set HGB Time:");
    initialized = true;
  }

  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);
  lcd.print(hgbOnMs / 1000);
  lcd.print(" seconds");
}

void updateSetOverrideScreen() {
  static bool initialized = false;
  if (!initialized) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Master Override:");
    initialized = true;
  }

  lcd.setCursor(0, 1);
  lcd.print("                ");
  lcd.setCursor(0, 1);
  if (useMasterOverride) {
    lcd.print("ENABLED ");
  } else {
    lcd.print("DISABLED");
  }
  
  lcd.setCursor(10, 1);
  if (slaveCommunicationError) {
    lcd.print("COM ERR");
  } else {
    lcd.print("COM OK ");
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

// ===================== MODE HANDLERS =====================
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

// ===================== CONTROL FUNCTIONS =====================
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
    lcd.print("EMERGENCY SHUTDOWN");
    lcd.setCursor(0,1);

    if (sys.fireAlarm) lcd.print("FIRE ALARM");
    else if (sys.pressureAlarm) lcd.print("PRESSURE FAULT");
    else if (sys.motorFault) lcd.print("MOTOR OVERCURRENT");
    else if (sys.compressorFault) lcd.print("COMPRESSOR FAULT");
    else lcd.print("UNKNOWN FAULT");

    lastDisplay = currentMillis;
  }
}
// ===================== SLAVE RS485 COMMUNICATION =====================
byte calculateChecksum(const char* data) {
  byte checksum = 0;
  int length = strlen(data);
  for (int i = 0; i < length; i++) {
    checksum ^= data[i];
  }
  return checksum;
}

// Completely rewrite the processSlaveResponse function
void processSlaveResponse() {
  static boolean inMessage = false;
  static char response[256];
  static int responseIndex = 0;
  
  unsigned long startTime = millis();
  
  // Process available data with timeout
  while (millis() - startTime < 500) {
    if (slaveRS485.available()) {
      char c = slaveRS485.read();
      
      if (c == '$') {  // Start of message
        inMessage = true;
        responseIndex = 0;
      } 
      else if (c == ';' && inMessage) {  // End of message
        response[responseIndex] = '\0';  // Null-terminate
        inMessage = false;
        
        // Verify checksum
        char* checksumPos = strstr(response, ",CHK:");
        if (checksumPos != NULL) {
          *checksumPos = '\0';  // Split message and checksum
          char* checksumStr = checksumPos + 5;
          
          byte calculatedChecksum = calculateChecksum(response);
          byte receivedChecksum = (byte)strtol(checksumStr, NULL, 16);
          
          if (calculatedChecksum == receivedChecksum) {
            Serial.print("Slave RX: ");
            Serial.println(response);
            
            // Reset communication timer
            lastSlaveResponseTime = millis();
            slaveCommunicationError = false;
            
            // Process the valid message
            processValidSlaveResponse(response);
            return;
          } else {
            Serial.print("Checksum mismatch! Calculated: ");
            Serial.print(calculatedChecksum, HEX);
            Serial.print(", Received: ");
            Serial.println(receivedChecksum, HEX);
          }
        } else {
          Serial.println("No checksum found in message");
        }
      } 
      else if (inMessage && responseIndex < sizeof(response) - 1) {
        response[responseIndex++] = c;
      }
    }
  }
  
  // If we get here, no valid message was received
  slaveCommunicationError = true;
  Serial.println("Slave: No valid response");
}

// New function to process validated messages
void processValidSlaveResponse(char* response) {
  // Check for FUMIGATION command (multiple formats)
  if (strncmp(response, "FUMIGATION", 10) == 0) {
    processFumigationCommand(response);
    return;
  }
  
  // Parse all data fields with improved reliability
  parseSlaveData(response);
}

// Update the parseSlaveData function to work with char arrays
void parseSlaveData(char* response) {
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

// Update the parseField function to work with char arrays
bool parseField(char* response, const char* key, float &value, float minVal, float maxVal) {
  char* keyPos = strstr(response, key);
  if (keyPos != NULL) {
    char* start = keyPos + strlen(key);
    char* end = strchr(start, ',');
    if (end == NULL) end = start + strlen(start);
    
    char temp = *end;
    *end = '\0';
    float newValue = atof(start);
    *end = temp;
    
    // Validate the value
    if (newValue >= minVal && newValue <= maxVal) {
      value = newValue;
      return true;
    } else {
      Serial.print("Invalid ");
      Serial.print(key);
      Serial.print(" value: ");
      Serial.println(newValue);
    }
  }
  return false;
}

// Overload for integer values
bool parseField(char* response, const char* key, int &value, int minVal, int maxVal) {
  char* keyPos = strstr(response, key);
  if (keyPos != NULL) {
    char* start = keyPos + strlen(key);
    char* end = strchr(start, ',');
    if (end == NULL) end = start + strlen(start);
    
    char temp = *end;
    *end = '\0';
    int newValue = atoi(start);
    *end = temp;
    
    // Validate the value
    if (newValue >= minVal && newValue <= maxVal) {
      value = newValue;
      return true;
    } else {
      Serial.print("Invalid ");
      Serial.print(key);
      Serial.print(" value: ");
      Serial.println(newValue);
    }
  }
  return false;
}

// Update the handleSlaveCommunication function to use the new protocol
void handleSlaveCommunication() {
  static bool wasInErrorState = false;
  static unsigned long lastRecoveryAttempt = 0;
  static unsigned long lastSlaveComm = 0;
  
  // Try to communicate with slave first (highest priority)
  if (millis() - lastSlaveComm >= 5000) {
    lastSlaveComm = millis();
    
    // Brief delay to ensure no sensor read is in progress
    delay(200);
    
    // Send STATUS command using the new protocol
    digitalWrite(slave_DE_RE, HIGH);
    delay(2);
    slaveRS485.print("$STATUS,CHK:");
    slaveRS485.print(calculateChecksum("STATUS"), HEX);
    slaveRS485.println(";");
    slaveRS485.flush();
    delay(2);
    digitalWrite(slave_DE_RE, LOW);
    
    Serial.println("Sent STATUS request to slave");
    
    processSlaveResponse();
    
    // Handle communication errors
    if (slaveCommunicationError) {
      if (millis() - lastRecoveryAttempt > 15000) {
        Serial.println("Attempting slave communication recovery...");
        digitalWrite(slave_DE_RE, HIGH);
        delay(2);
        slaveRS485.print("$PING,CHK:");
        slaveRS485.print(calculateChecksum("PING"), HEX);
        slaveRS485.println(";");
        slaveRS485.flush();
        delay(2);
        digitalWrite(slave_DE_RE, LOW);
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
void sendRS485ToSlave(const char* command) {
  digitalWrite(slave_DE_RE, HIGH);
  delay(2);  // Increased delay for reliable switching
  
  // Add start marker
  slaveRS485.print("$");
  slaveRS485.print(command);
  
  // Calculate and add checksum
  byte checksum = calculateChecksum(command);
  slaveRS485.print(",CHK:");
  slaveRS485.print(checksum, HEX);
  
  // Add end marker
  slaveRS485.println(";");
  
  slaveRS485.flush();
  delay(2);  // Increased delay for reliable switching
  digitalWrite(slave_DE_RE, LOW);
  
  Serial.print("Slave TX: "); 
  Serial.println(command);
}
void processFumigationCommand(char* response) {
  Serial.print("Processing fumigation command: ");
  Serial.println(response);
  
  // Format 1: "FUMIGATION START 30" (with duration in minutes)
  if (strncmp(response, "FUMIGATION START", 16) == 0) {
    char* space = strrchr(response, ' ');
    if (space != NULL) {
      unsigned long minutes = atoi(space + 1);
      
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
  if (strncmp(response, "FUMIGATION:ON", 13) == 0) {
    sys.fumigationMode = true;
    sys.fumigationStartTime = millis();
    
    // Extract remaining time if available
    char* timePos = strstr(response, "TIME:");
    if (timePos != NULL) {
      unsigned long minutes = atoi(timePos + 5);
      sys.fumigationDuration = minutes * 60000UL;
      Serial.print("FUMIGATION MODE ACTIVATED for ");
      Serial.print(minutes);
      Serial.println(" minutes");
    } else {
      // Default duration if not specified
      sys.fumigationDuration = 30 * 60000UL; // 30 minutes
      Serial.println("FUMIGATION MODE ACTIVATED for 30 minutes (default)");
    }
    
    setVFDFrequency(50.0);
    return;
  }
  
  // Format 3: "FUMIGATION:OFF" or "FUMIGATION STOP"
  if (strncmp(response, "FUMIGATION:OFF", 14) == 0 || 
      strcmp(response, "FUMIGATION STOP") == 0) {
    sys.fumigationMode = false;
    Serial.println("FUMIGATION MODE DEACTIVATED");
    
    // Restore normal VFD frequency
    setVFDFrequency(20.0);
    return;
  }
  
  // Format 4: Simple "FUMIGATION 1" or "FUMIGATION 0"
  if (strncmp(response, "FUMIGATION ", 11) == 0) {
    char* modeStr = response + 11;
    
    if (strcmp(modeStr, "1") == 0 || strcasecmp(modeStr, "ON") == 0) {
      sys.fumigationMode = true;
      sys.fumigationStartTime = millis();
      sys.fumigationDuration = 30 * 60000UL; // Default 30 minutes
      Serial.println("FUMIGATION MODE ACTIVATED (simple format) for 30 minutes");
      setVFDFrequency(50.0);
      return;
    } 
    else if (strcmp(modeStr, "0") == 0 || strcasecmp(modeStr, "OFF") == 0) {
      sys.fumigationMode = false;
      Serial.println("FUMIGATION MODE DEACTIVATED");
      setVFDFrequency(20.0);
      return;
    }
  }
  
  // If we get here, it's an unknown format
  Serial.print("Unknown fumigation command format: ");
  Serial.println(response);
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

void findDS18B20Sensors() {
  Serial.println("Scanning for DS18B20 sensors...");
  
  
  sensors_CHW.begin();
  numberOfSensors = sensors_CHW.getDeviceCount();
  Serial.print("Found ");
  Serial.print(numberOfSensors);
  Serial.println(" sensors.");

  byte addr[8];
  for (int i = 0; i < numberOfSensors; i++) {
   
    if (sensors_CHW.getAddress(addr, i)) {
      Serial.print("Sensor ");
      Serial.print(i+1);
      Serial.print(" Address: ");
      for (int j = 0; j < 8; j++) {
        if (addr[j] < 16) Serial.print("0");
        Serial.print(addr[j], HEX);
        if (j < 7) Serial.print(" ");
      }
      Serial.println();
      
      if (i == 0) {
        memcpy(chwInletAddr, addr, 8);
        Serial.println("-> Assigned as Chiller Inlet");
      } else if (i == 1) {
        memcpy(chwOutletAddr, addr, 8);
        Serial.println("-> Assigned as Chiller Outlet");
      } else if (i == 2) {
        memcpy(coilInletAddr, addr, 8);
        Serial.println("-> Assigned as Coil Inlet");
      } else if (i == 3) {
        memcpy(coilOutletAddr, addr, 8);
        Serial.println("-> Assigned as Coil Outlet");
      }
    }
  }
  
  // Set all found sensors to 12-bit resolution
  for (int i = 0; i < numberOfSensors; i++) {
    sensors_CHW.setResolution(12);
  }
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
} 