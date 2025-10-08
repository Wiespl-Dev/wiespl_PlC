#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "Adafruit_SHT31.h"                           
#include <SoftwareSerial.h>
#include <ModbusMaster.h>

// ===================== PIN DEFINITIONS =====================
const int sensorPins[10] = {22, 23, 24, 25, 26, 27, 28, 29, 30, 31};
const int relayPins[10]  = {34, 35, 36, 33, 37, 32, 38, 39, 40, 41};
const int pwmPins[10]    = {3, 4, 5, 6, 7, 8, 9, 44, 45, 46};
const int rs485ControlPin = 2;
const int fumigationRelayPin = 42;

// ===================== XY-MD03 SENSOR CONFIG =====================
const byte XY_MD03_ADDRESS = 1;
ModbusMaster xyMd03Node;
unsigned long lastXYMD03ReadTime = 0;
const unsigned long XY_MD03_READ_INTERVAL = 2000;
bool xyMd03SensorError = false;

// ===================== GAS SENSOR CONFIG =====================
String gasNames[10] = {
  "Oxygen", "CO2", "CO", "LPG", "CH4",
  "H2", "NH3", "H2S", "NO2", "SO2"
};

// ===================== SYSTEM VARIABLES =====================
Adafruit_SHT31 sht31 = Adafruit_SHT31();
LiquidCrystal_I2C lcd(0x27, 16, 2);
SoftwareSerial rs485Serial(10, 11);

// Control Variables
float tempSP = 25.0;
float humSP = 55.0;
bool nightMode = false;
int lightIntensity[10] = {0};
bool relayStates[10] = {false};

// Fumigation Variables
bool fumigationMode = false;
unsigned long fumigationStartTime = 0;
unsigned long fumigationDuration = 0;

// Sensor Data
float temperature = 0.0;
float humidity = 0.0;

// Display Variables
int showPage = 0;
int emptyGasIndex = 0;
String emptyGasList[10];
int emptyGasCount = 0;
bool lastGasState[10] = {false};

// RS485 Communication
String receivedString = "";
unsigned long lastReceiveTime = 0;
const unsigned long RECEIVE_TIMEOUT = 1000;

// ESP32 Communication
String esp32Command = "";
unsigned long lastEsp32ResponseTime = 0;
const unsigned long ESP32_RESPONSE_TIMEOUT = 1000;

// USB Communication
String usbCommand = "";
unsigned long lastUsbResponseTime = 0;
const unsigned long USB_RESPONSE_TIMEOUT = 1000;

// Flag to indicate setpoint change
bool setpointsChanged = false;

// ===================== SETUP =====================
void setup() {
  Serial.begin(9600);
  rs485Serial.begin(9600);
  Serial1.begin(9600);

  // Initialize XY-MD03 sensor
  xyMd03Node.begin(XY_MD03_ADDRESS, rs485Serial);
  xyMd03Node.preTransmission([]() {
    digitalWrite(rs485ControlPin, HIGH);
  });
  xyMd03Node.postTransmission([]() {
    digitalWrite(rs485ControlPin, LOW);
  });

  // Initialize SHT31 sensor
  if (!sht31.begin(0x44)) {
    Serial.println("SHT31 not found!");
  }

  // Initialize LCD
  lcd.init();
  lcd.backlight();
  lcd.print("System Booting...");
  delay(2000);

  // Initialize I/O pins
  for (int i = 0; i < 10; i++) {
    pinMode(relayPins[i], OUTPUT);
    digitalWrite(relayPins[i], LOW);
    
    pinMode(pwmPins[i], OUTPUT);
    analogWrite(pwmPins[i], 0);
    
    pinMode(sensorPins[i], INPUT_PULLUP);
    
    relayStates[i] = true;
    lightIntensity[i] = 255;
  }

  pinMode(fumigationRelayPin, OUTPUT);
  digitalWrite(fumigationRelayPin, HIGH);

  pinMode(rs485ControlPin, OUTPUT);
  digitalWrite(rs485ControlPin, LOW);

  Serial.println("Slave Device Ready");
  lcd.clear();
  lcd.print("RS485 Slave Ready");
}

// ===================== MAIN LOOP =====================
void loop() {
  // 1. Process ESP32 incoming messages (HIGH PRIORITY)
  handleESP32Communication();
  
  // 2. Process RS485 incoming messages
  handleRS485Communication();
  
  // 3. Process USB incoming messages
  handleUSBCommunication();
  
  // 4. Update sensor readings
  static unsigned long lastSensorUpdate = 0;
  if (millis() - lastSensorUpdate >= 2000) {
    lastSensorUpdate = millis();
    updateSensorReadings();
    updateGasStates();
    
    Serial.print("Temp: "); Serial.print(temperature, 1);
    Serial.print("°C, Hum: "); Serial.print(humidity, 1);
    Serial.print("%, TSP: "); Serial.print(tempSP);
    Serial.print("°C, HSP: "); Serial.print(humSP);
    Serial.print("%, Night: "); Serial.println(nightMode ? "ON" : "OFF");
  }
  
  // 5. Update actuator outputs
  updateOutputs();

  // 6. Check fumigation timer
  checkFumigationTimer();

  // 7. Send heartbeat/data periodically
  static unsigned long lastDataSend = 0;
  if (millis() - lastDataSend >= 5000) {
    lastDataSend = millis();
    sendSensorData();
  }

  // 8. Immediately send setpoints if they changed
  if (setpointsChanged) {
    sendSetpointsOnly();
    setpointsChanged = false;
  }

  // 9. Update display (every 2 seconds)
  static unsigned long lastDisplayUpdate = 0;
  if (millis() - lastDisplayUpdate >= 2000) {
    lastDisplayUpdate = millis();
    updateDisplay();
  }
  
  debugCommunication();
  delay(100);
}

// ===================== USB COMMUNICATION =====================
void handleUSBCommunication() {
  // Check for incoming data from USB
  while (Serial.available()) {
    char c = Serial.read();
    
    // Process command when newline is received
    if (c == '\n' || c == '\r') {
      if (usbCommand.length() > 0) {
        Serial.print("USB Command: ");
        Serial.println(usbCommand);
        
        // Process the complete command
        processUSBCommand(usbCommand);
        
        usbCommand = "";
        lastUsbResponseTime = millis();
      }
    } else {
      usbCommand += c;
      lastUsbResponseTime = millis();
    }
  }
  
  // Clear buffer if timeout occurs
  if (usbCommand.length() > 0 && millis() - lastUsbResponseTime > USB_RESPONSE_TIMEOUT) {
    Serial.print("USB Timeout, clearing buffer: ");
    Serial.println(usbCommand);
    usbCommand = "";
  }
}

void processUSBCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  
  if (cmd == "GET_DATA") {
    sendUSBData();
  }
  else if (cmd == "GET_STATUS") {
    sendUSBStatus();
  }
  else if (cmd == "GET_SENSORS") {
    sendUSBSensorData();
  }
  else if (cmd == "GET_ACTUATORS") {
    sendUSBActuatorData();
  }
  else if (cmd.startsWith("SETT")) {
    float newTemp = constrain(cmd.substring(4).toFloat(), 15.0, 35.0);
    if (newTemp != tempSP) {
      tempSP = newTemp;
      setpointsChanged = true;
      Serial.print("Temp SP changed to: "); Serial.println(tempSP);
      sendUSBConfirmation("TEMP_SET", String(tempSP));
    }
  } 
  else if (cmd.startsWith("SETH")) {
    float newHum = constrain(cmd.substring(4).toFloat(), 30.0, 80.0);
    if (newHum != humSP) {
      humSP = newHum;
      setpointsChanged = true;
      Serial.print("Hum SP changed to: "); Serial.println(humSP);
      sendUSBConfirmation("HUM_SET", String(humSP));
    }
  } 
  else if (cmd == "NIGHT ON") {
    nightMode = true;
    setpointsChanged = true;
    Serial.println("Night Mode ON");
    sendUSBConfirmation("NIGHT_MODE", "ON");
  } 
  else if (cmd == "NIGHT OFF") {
    nightMode = false;
    setpointsChanged = true;
    Serial.println("Night Mode OFF");
    sendUSBConfirmation("NIGHT_MODE", "OFF");
  }
  else if (cmd.startsWith("LED")) {
    int spaceIndex = cmd.indexOf(' ');
    if (spaceIndex != -1) {
      String ledNumStr = cmd.substring(3, spaceIndex);
      String action = cmd.substring(spaceIndex + 1);
      action.toUpperCase();
      
      int ledNum = ledNumStr.toInt();
      if (ledNum >= 1 && ledNum <= 10) {
        int idx = ledNum - 1;
        
        if (action == "ON") {
          lightIntensity[idx] = 255;
          Serial.print("LED "); Serial.print(ledNum); Serial.println(" ON");
          updateOutputs();
          sendUSBConfirmation("LED", String(ledNum) + ":ON");
        } 
        else if (action == "OFF") {
          lightIntensity[idx] = 0;
          Serial.print("LED "); Serial.print(ledNum); Serial.println(" OFF");
          updateOutputs();
          sendUSBConfirmation("LED", String(ledNum) + ":OFF");
        } 
        else if (action.startsWith("SET")) {
          int val = action.substring(3).toInt();
          lightIntensity[idx] = constrain(val, 0, 255);
          Serial.print("LED "); Serial.print(ledNum); 
          Serial.print(" set to "); Serial.println(val);
          updateOutputs();
          sendUSBConfirmation("LED", String(ledNum) + ":" + String(val));
        }
      } else {
        sendUSBError("Invalid LED number (1-10)");
      }
    } else {
      sendUSBError("Invalid LED command format");
    }
  }
  else if (cmd == "ALL ON") {
    for (int i = 0; i < 10; i++) {
      lightIntensity[i] = 255;
    }
    updateOutputs();
    Serial.println("All relays and LEDs turned ON");
    sendUSBConfirmation("ALL_LEDS", "ON");
  }
  else if (cmd == "ALL OFF") {
    for (int i = 0; i < 10; i++) {
      lightIntensity[i] = 0;
    }
    updateOutputs();
    Serial.println("All relays and LEDs turned OFF");
    sendUSBConfirmation("ALL_LEDS", "OFF");
  }
  else if (cmd.startsWith("FUMIGATION")) {
    if (cmd == "FUMIGATION STATUS") {
      Serial.print("Fumigation Mode: ");
      Serial.println(fumigationMode ? "ON" : "OFF");
      if (fumigationMode) {
        unsigned long remaining = (fumigationDuration - (millis() - fumigationStartTime)) / 60000;
        Serial.print("Time remaining: ");
        Serial.print(remaining);
        Serial.println(" minutes");
      }
      sendUSBFumigationStatus();
    }
  }
  else if (cmd == "HELP") {
    sendUSBHelp();
  }
  else {
    sendUSBError("Unknown command");
  }
}

void sendUSBData() {
  Serial.println("DATA_START");
  Serial.print("TEMP:"); Serial.println(temperature, 1);
  Serial.print("HUM:"); Serial.println(humidity, 1);
  Serial.print("TSP:"); Serial.println(tempSP, 1);
  Serial.print("HSP:"); Serial.println(humSP, 1);
  Serial.print("NIGHT:"); Serial.println(nightMode ? "1" : "0");
  Serial.print("SENSOR:"); Serial.println(xyMd03SensorError ? "SHT31" : "XY-MD03");
  Serial.print("EMPTY_GASES:"); Serial.println(emptyGasCount);
  
  Serial.print("FUMIGATION:"); Serial.println(fumigationMode ? "1" : "0");
  if (fumigationMode) {
    unsigned long remaining = (fumigationDuration - (millis() - fumigationStartTime)) / 60000;
    Serial.print("FUM_TIME:"); Serial.println(remaining);
  }
  
  Serial.println("RELAY_STATES");
  for (int i = 0; i < 10; i++) {
    Serial.print(i+1); Serial.print(":"); 
    Serial.println(relayStates[i] ? "1" : "0");
  }
  
  Serial.println("LED_STATES");
  for (int i = 0; i < 10; i++) {
    Serial.print(i+1); Serial.print(":"); 
    Serial.println(lightIntensity[i]);
  }
  
  Serial.println("EMPTY_GASES_LIST");
  for (int i = 0; i < emptyGasCount; i++) {
    Serial.println(emptyGasList[i]);
  }
  
  Serial.println("DATA_END");
}

void sendUSBStatus() {
  Serial.println("STATUS_START");
  Serial.print("SYSTEM:"); Serial.println("RUNNING");
  Serial.print("UPTIME:"); Serial.println(millis() / 1000);
  Serial.print("TEMP:"); Serial.print(temperature, 1); Serial.println("C");
  Serial.print("HUM:"); Serial.print(humidity, 1); Serial.println("%");
  Serial.print("TSP:"); Serial.print(tempSP, 1); Serial.println("C");
  Serial.print("HSP:"); Serial.print(humSP, 1); Serial.println("%");
  Serial.print("NIGHT:"); Serial.println(nightMode ? "ON" : "OFF");
  Serial.print("SENSOR:"); Serial.println(xyMd03SensorError ? "SHT31 (Backup)" : "XY-MD03 (Primary)");
  Serial.print("EMPTY_GASES:"); Serial.println(emptyGasCount);
  
  Serial.print("FUMIGATION:"); Serial.println(fumigationMode ? "ACTIVE" : "INACTIVE");
  if (fumigationMode) {
    unsigned long remaining = (fumigationDuration - (millis() - fumigationStartTime)) / 60000;
    Serial.print("FUM_TIME_LEFT:"); Serial.print(remaining); Serial.println("min");
  }
  
  Serial.println("STATUS_END");
}

void sendUSBSensorData() {
  Serial.println("SENSOR_DATA_START");
  Serial.print("TEMP:"); Serial.print(temperature, 1); Serial.println("C");
  Serial.print("HUM:"); Serial.print(humidity, 1); Serial.println("%");
  Serial.print("SENSOR_TYPE:"); Serial.println(xyMd03SensorError ? "SHT31" : "XY-MD03");
  Serial.print("LAST_READ:"); Serial.println(millis() / 1000);
  Serial.println("SENSOR_DATA_END");
}

void sendUSBActuatorData() {
  Serial.println("ACTUATOR_DATA_START");
  Serial.println("RELAY_STATES");
  for (int i = 0; i < 10; i++) {
    Serial.print(i+1); Serial.print(":"); 
    Serial.print(gasNames[i]); Serial.print(":");
    Serial.println(relayStates[i] ? "ON" : "OFF");
  }
  
  Serial.println("LED_STATES");
  for (int i = 0; i < 10; i++) {
    Serial.print(i+1); Serial.print(":"); 
    Serial.print(gasNames[i]); Serial.print(":");
    Serial.println(lightIntensity[i]);
  }
  
  Serial.print("FUMIGATION_RELAY:"); Serial.println(fumigationMode ? "ON" : "OFF");
  Serial.println("ACTUATOR_DATA_END");
}

void sendUSBFumigationStatus() {
  Serial.println("FUMIGATION_STATUS_START");
  Serial.print("STATUS:"); Serial.println(fumigationMode ? "ACTIVE" : "INACTIVE");
  if (fumigationMode) {
    unsigned long remaining = (fumigationDuration - (millis() - fumigationStartTime)) / 60000;
    Serial.print("TIME_LEFT:"); Serial.print(remaining); Serial.println("min");
    Serial.print("DURATION:"); Serial.print(fumigationDuration / 60000); Serial.println("min");
    Serial.print("PROGRESS:"); 
    float progress = 100.0 * (millis() - fumigationStartTime) / fumigationDuration;
    Serial.print(progress, 1); Serial.println("%");
  }
  Serial.println("FUMIGATION_STATUS_END");
}

void sendUSBConfirmation(String type, String value) {
  Serial.print("CONFIRM:");
  Serial.print(type);
  Serial.print(":");
  Serial.println(value);
}

void sendUSBError(String message) {
  Serial.print("ERROR:");
  Serial.println(message);
}

void sendUSBHelp() {
  Serial.println("HELP_START");
  Serial.println("=== USB COMMANDS ===");
  Serial.println("GET_DATA - Get all system data");
  Serial.println("GET_STATUS - Get system status");
  Serial.println("GET_SENSORS - Get sensor data only");
  Serial.println("GET_ACTUATORS - Get actuator states");
  Serial.println("SETT25.5 - Set temperature setpoint (15.0-35.0)");
  Serial.println("SETH60.0 - Set humidity setpoint (30.0-80.0)");
  Serial.println("NIGHT ON/OFF - Toggle night mode");
  Serial.println("LED1 ON/OFF - Control individual LEDs (1-10)");
  Serial.println("LED1 SET150 - Set LED intensity (0-255)");
  Serial.println("ALL ON/OFF - Control all LEDs");
  Serial.println("FUMIGATION STATUS - Get fumigation status");
  Serial.println("HELP - Show this help");
  Serial.println("=== END ===");
  Serial.println("HELP_END");
}

// ===================== ESP32 COMMUNICATION =====================
void handleESP32Communication() {
  // Check for incoming data from ESP32 with higher priority
  while (Serial1.available()) {
    char c = Serial1.read();
    
    // Process command when newline is received
    if (c == '\n' || c == '\r') {
      if (esp32Command.length() > 0) {
        Serial.print("ESP32 Command: ");
        Serial.println(esp32Command);
        
        // Process the complete command
        processESP32Command(esp32Command);
        
        esp32Command = "";
        lastEsp32ResponseTime = millis();
      }
    } else {
      esp32Command += c;
      lastEsp32ResponseTime = millis();
    }
  }
  
  // Clear buffer if timeout occurs
  if (esp32Command.length() > 0 && millis() - lastEsp32ResponseTime > ESP32_RESPONSE_TIMEOUT) {
    Serial.print("ESP32 Timeout, clearing buffer: ");
    Serial.println(esp32Command);
    esp32Command = "";
  }
}

void processESP32Command(String cmd) {
  cmd.trim();
  
  // Check for fumigation commands first
  if (cmd.startsWith("FUMIGATION")) {
    processFumigationCommand(cmd);
  }
  else if (cmd == "STATUS") {
    sendStatusResponse();
  }
  else if (cmd == "GET_SENSORS") {
    sendSensorDataResponse();
  }
  else {
    // Process other commands
    processCommand(cmd);
  }
}

void processFumigationCommand(String cmd) {
  Serial.print("Processing fumigation command: ");
  Serial.println(cmd);
  
  if (cmd.startsWith("FUMIGATION START")) {
    int spaceIndex = cmd.lastIndexOf(' ');
    if (spaceIndex != -1) {
      String durationStr = cmd.substring(spaceIndex + 1);
      unsigned long minutes = durationStr.toInt();
      
      if (minutes > 0) {
        startFumigation(minutes * 60000);
        Serial1.println("FUMIGATION:STARTED");
      } else {
        Serial1.println("FUMIGATION:ERROR:Invalid duration");
      }
    } else {
      Serial1.println("FUMIGATION:ERROR:No duration specified");
    }
  } 
  else if (cmd == "FUMIGATION STOP") {
    stopFumigation();
    Serial1.println("FUMIGATION:STOPPED");
  }
  else {
    Serial.print("Unknown fumigation command: ");
    Serial.println(cmd);
    Serial1.println("FUMIGATION:ERROR:Unknown command");
  }
}

// ===================== FUMIGATION FUNCTIONS =====================
void checkFumigationTimer() {
  if (fumigationMode && millis() - fumigationStartTime >= fumigationDuration) {
    stopFumigation();
    Serial.println("Fumigation completed automatically");
  }
}

void startFumigation(unsigned long durationMs) {
  fumigationMode = true;
  fumigationStartTime = millis();
  fumigationDuration = durationMs;
  digitalWrite(fumigationRelayPin, LOW);
  
  Serial.print("Fumigation started for ");
  Serial.print(fumigationDuration / 60000);
  Serial.println(" minutes");
  
  sendFumigationCommandToMaster(durationMs);
}

void stopFumigation() {
  fumigationMode = false;
  digitalWrite(fumigationRelayPin, HIGH);
  Serial.println("Fumigation stopped");
  
  sendFumigationStatusToMaster();
}

void sendFumigationCommandToMaster(unsigned long durationMs) {
  digitalWrite(rs485ControlPin, HIGH);
  delayMicroseconds(10);
  
  rs485Serial.print("FUMIGATION START ");
  rs485Serial.print(durationMs / 60000);
  rs485Serial.println();
  
  delayMicroseconds(10);
  digitalWrite(rs485ControlPin, LOW);
  
  Serial.println("Fumigation command forwarded to master");
}

void sendFumigationStatusToMaster() {
  digitalWrite(rs485ControlPin, HIGH);
  delayMicroseconds(10);
  
  rs485Serial.print("FUMIGATION:");
  rs485Serial.print(fumigationMode ? "ON" : "OFF");
  if (fumigationMode) {
    rs485Serial.print(",TIME:");
    rs485Serial.print((fumigationDuration - (millis() - fumigationStartTime)) / 60000);
    rs485Serial.print("min");
  }
  rs485Serial.println();
  
  delayMicroseconds(10);
  digitalWrite(rs485ControlPin, LOW);
}

// ===================== SENSOR DATA RESPONSE =====================
void sendSensorDataResponse() {
  Serial1.print("TEMP:");
  Serial1.print(temperature, 1);
  Serial1.print(",HUM:");
  Serial1.print(humidity, 1);
  Serial1.print(",EMPTY_GASES:");
  Serial1.print(emptyGasCount);
  
  if (emptyGasCount > 0) {
    Serial1.print(",GASES:");
    for (int i = 0; i < emptyGasCount; i++) {
      if (i > 0) Serial1.print(";");
      Serial1.print(emptyGasList[i]);
    }
  }
  
  Serial1.print(",FUMIGATION:");
  Serial1.print(fumigationMode ? "1" : "0");
  if (fumigationMode) {
    Serial1.print(",FUM_TIME:");
    Serial1.print((fumigationDuration - (millis() - fumigationStartTime)) / 60000);
  }
  
  Serial1.print(",RELAYS:");
  for (int i = 0; i < 10; i++) {
    if (i > 0) Serial1.print(";");
    Serial1.print(relayStates[i] ? "1" : "0");
  }
  
  Serial1.println();
  Serial.println("Sent sensor data with gas status to ESP32");
}

// ===================== STATUS RESPONSE =====================
void sendStatusResponse() {
  Serial1.print("TEMP:");
  Serial1.print(temperature, 1);
  Serial1.print(",HUM:");
  Serial1.print(humidity, 1);
  Serial1.print(",TSP:");
  Serial1.print(tempSP, 1);
  Serial1.print(",HSP:");
  Serial1.print(humSP, 1);
  Serial1.print(",NIGHT:");
  Serial1.print(nightMode ? "1" : "0");
  Serial1.print(",EMPTY_GASES:");
  Serial1.print(emptyGasCount);
  
  Serial1.print(",FUMIGATION:");
  Serial1.print(fumigationMode ? "1" : "0");
  if (fumigationMode) {
    Serial1.print(",FUM_TIME:");
    Serial1.print((fumigationDuration - (millis() - fumigationStartTime)) / 60000);
  }
  
  Serial1.print(",RELAYS:");
  for (int i = 0; i < 10; i++) {
    if (i > 0) Serial1.print(";");
    Serial1.print(relayStates[i] ? "1" : "0");
  }
  
  Serial1.print(",LEDS:");
  for (int i = 0; i < 10; i++) {
    if (i > 0) Serial1.print(";");
    Serial1.print(lightIntensity[i]);
  }
  
  if (emptyGasCount > 0) {
    Serial1.print(",GASES:");
    for (int i = 0; i < emptyGasCount; i++) {
      if (i > 0) Serial1.print(";");
      Serial1.print(emptyGasList[i]);
    }
  }
  
  Serial1.println();
  Serial.println("Sent full status with gas info to ESP32");
}

// ===================== OUTPUT CONTROL =====================
void updateOutputs() {
  for (int i = 0; i < 10; i++) {
    if (nightMode) {
      lightIntensity[i] = min(lightIntensity[i], 100);
    }
    
    if (lightIntensity[i] > 0) {
      digitalWrite(relayPins[i], LOW);
      relayStates[i] = true;
    } else {
      digitalWrite(relayPins[i], HIGH);
      relayStates[i] = false;
    }
    
    analogWrite(pwmPins[i], lightIntensity[i]);
  }
}

// ===================== SERIAL COMMAND PROCESSING =====================
String command = "";

void processSerialInput() {
  while (Serial.available()) {
    char inChar = (char)Serial.read();
    if (inChar == '\n' || inChar == '\r') {
      if (command.length() > 0) {
        processCommand(command);
        command = "";
      }
    } else {
      command += inChar;
    }
  }
}

void processCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  Serial.print("Processing command: ");
  Serial.println(cmd);

  if (cmd == "GET_SENSORS") {
    Serial.print("TEMP:");
    Serial.print(temperature, 1);
    Serial.print(",HUM:");
    Serial.print(humidity, 1);
    Serial.print(",SENSOR:");
    Serial.println(xyMd03SensorError ? "SHT31" : "XY-MD03");
    return;
  }
  else if (cmd == "STATUS") {
    sendStatusResponseSerial();
    return;
  }
  else if (cmd.startsWith("SETT")) {
    float newTemp = constrain(cmd.substring(4).toFloat(), 15.0, 35.0);
    if (newTemp != tempSP) {
      tempSP = newTemp;
      setpointsChanged = true;
      Serial.print("Temp SP changed to: "); Serial.println(tempSP);
    }
  } 
  else if (cmd.startsWith("SETH")) {
    float newHum = constrain(cmd.substring(4).toFloat(), 30.0, 80.0);
    if (newHum != humSP) {
      humSP = newHum;
      setpointsChanged = true;
      Serial.print("Hum SP changed to: "); Serial.println(humSP);
    }
  } 
  else if (cmd == "NIGHT ON") {
    nightMode = true;
    setpointsChanged = true;
    Serial.println("Night Mode ON");
  } 
  else if (cmd == "NIGHT OFF") {
    nightMode = false;
    setpointsChanged = true;
    Serial.println("Night Mode OFF");
  } 
  else if (cmd.startsWith("LED")) {
    int spaceIndex = cmd.indexOf(' ');
    if (spaceIndex != -1) {
      String ledNumStr = cmd.substring(3, spaceIndex);
      String action = cmd.substring(spaceIndex + 1);
      action.toUpperCase();
      
      int ledNum = ledNumStr.toInt();
      if (ledNum >= 1 && ledNum <= 10) {
        int idx = ledNum - 1;
        
        if (action == "ON") {
          lightIntensity[idx] = 255;
          Serial.print("LED "); Serial.print(ledNum); Serial.println(" ON");
          updateOutputs();
        } 
        else if (action == "OFF") {
          lightIntensity[idx] = 0;
          Serial.print("LED "); Serial.print(ledNum); Serial.println(" OFF");
          updateOutputs();
        } 
        else if (action.startsWith("SET")) {
          int val = action.substring(3).toInt();
          lightIntensity[idx] = constrain(val, 0, 255);
          Serial.print("LED "); Serial.print(ledNum); 
          Serial.print(" set to "); Serial.println(val);
          updateOutputs();
        }
      } else {
        Serial.println("Invalid LED number (1-10)");
      }
    } else {
      Serial.println("Invalid LED command format");
    }
  }
  else if (cmd == "HELP") {
    Serial.println("\n===== COMMAND HELP =====");
    Serial.println("SETT25.5 - Set temperature setpoint (15.0-35.0)");
    Serial.println("SETH60.0 - Set humidity setpoint (30.0-80.0)");
    Serial.println("NIGHT ON/OFF - Toggle night mode");
    Serial.println("LED1 ON/OFF - Control individual LEDs (1-10) and relays");
    Serial.println("LED1 SET150 - Set LED intensity (0-255) and control relay");
    Serial.println("STATUS - Show system status");
    Serial.println("GET_SENSORS - Get sensor data only");
    Serial.println("HELP - Show this help");
  }
  else if (cmd == "SENDTEST") {
    sendSensorData();
  }
  else if (cmd == "SEND_SETPOINTS") {
    sendSetpointsOnly();
  }
  else if (cmd == "SENSOR_STATUS") {
    Serial.print("Active Sensor: ");
    Serial.println(xyMd03SensorError ? "SHT31 (Backup)" : "XY-MD03 (Primary)");
  }
  else if (cmd == "ALL ON") {
    for (int i = 0; i < 10; i++) {
      lightIntensity[i] = 255;
    }
    updateOutputs();
    Serial.println("All relays and LEDs turned ON");
  }
  else if (cmd == "ALL OFF") {
    for (int i = 0; i < 10; i++) {
      lightIntensity[i] = 0;
    }
    updateOutputs();
    Serial.println("All relays and LEDs turned OFF");
  }
  else if (cmd.startsWith("FUMIGATION")) {
    if (cmd == "FUMIGATION STATUS") {
      Serial.print("Fumigation Mode: ");
      Serial.println(fumigationMode ? "ON" : "OFF");
      if (fumigationMode) {
        unsigned long remaining = (fumigationDuration - (millis() - fumigationStartTime)) / 60000;
        Serial.print("Time remaining: ");
        Serial.print(remaining);
        Serial.println(" minutes");
      }
    } else {
      Serial.println("Fumigation can only be controlled via ESP32");
    }
  }
  else {
    Serial.println("Unknown command. Type HELP for available commands.");
  }
}

// ===================== SENSOR FUNCTIONS =====================
void updateSensorReadings() {
  if (millis() - lastXYMD03ReadTime >= XY_MD03_READ_INTERVAL) {
    lastXYMD03ReadTime = millis();
    
    // Try to read from XY-MD03 first
    bool xySuccess = readXYMD03Sensor();
    
    // Only fall back to SHT31 if XY-MD03 completely fails
    if (!xySuccess) {
      Serial.println("Falling back to SHT31 sensor");
      float temp = sht31.readTemperature();
      float hum = sht31.readHumidity();
      
      if (!isnan(temp)) {
        temperature = temp;
        Serial.print("SHT31 Temp: ");
        Serial.print(temperature);
        Serial.println("C");
      }
      
      if (!isnan(hum)) {
        humidity = hum;
        Serial.print("SHT31 Hum: ");
        Serial.print(humidity);
        Serial.println("%");
      }
    }
    
    updateGasStates();
    
    Serial.print("Temp: "); Serial.print(temperature, 1);
    Serial.print("°C, Hum: "); Serial.print(humidity, 1);
    Serial.print("%, TSP: "); Serial.print(tempSP);
    Serial.print("°C, HSP: "); Serial.print(humSP);
    Serial.print("%, Night: "); Serial.println(nightMode ? "ON" : "OFF");
  }
}
bool readXYMD03Sensor() {
  const int TIMEOUT = 500;   // ms to wait for reply
  const int MAX_RETRIES = 1;
  
  for (int attempt = 1; attempt <= MAX_RETRIES; attempt++) {
    // Send READ command
    digitalWrite(rs485ControlPin, HIGH);
    delay(2);
    rs485Serial.print("READ\r\n");
    rs485Serial.flush();
    delay(2);
    digitalWrite(rs485ControlPin, LOW);

    // Collect response
    String response = "";
    unsigned long startTime = millis();
    while (millis() - startTime < TIMEOUT) {
      while (rs485Serial.available()) {
        char c = rs485Serial.read();
        if (c == '\n') {
          response.trim();
          break;
        } else {
          response += c;
        }
      }
      if (response.endsWith("%")) break; // got full reading
    }

    if (response.length() > 0) {
      // Example: "23.5℃,57.6%"
      response.replace("℃", "");
      response.replace("%", "");
      response.replace("C", "");  // extra safe

      int commaIndex = response.indexOf(',');
      if (commaIndex > 0) {
        String tempStr = response.substring(0, commaIndex);
        String humStr  = response.substring(commaIndex + 1);

        temperature = tempStr.toFloat();
        humidity    = humStr.toFloat();
        xyMd03SensorError = false;

        Serial.print("XY-MD03 (Attempt ");
        Serial.print(attempt);
        Serial.print("): T=");
        Serial.print(temperature);
        Serial.print("C, H=");
        Serial.print(humidity);
        Serial.println("%");

        return true;
      }
    }

    // Retry if failed
    if (attempt < MAX_RETRIES) {
      Serial.print("XY-MD03 attempt ");
      Serial.print(attempt);
      Serial.println(" failed, retrying...");
      delay(50);
    }
  }

  // All attempts failed
  xyMd03SensorError = true;
  Serial.println("XY-MD03: All attempts failed");
  return false;
}


void updateGasStates() {
  bool gasStatesChanged = false;
  for (int i = 0; i < 10; i++) {
    bool currentState = (digitalRead(sensorPins[i]) == HIGH);
    if (currentState != lastGasState[i]) {
      gasStatesChanged = true;
      lastGasState[i] = currentState;
    }
  }
  
  if (gasStatesChanged) {
    emptyGasCount = 0;
    for (int i = 0; i < 10; i++) {
      if (lastGasState[i]) {
        if (emptyGasCount < 10) {
          emptyGasList[emptyGasCount] = gasNames[i];
          emptyGasCount++;
        }
      }
    }
    emptyGasIndex = 0;
    
    sendSensorDataResponse();
    Serial.println("Gas state changed – update sent to ESP32");
  }
}

// ===================== DISPLAY FUNCTIONS =====================
void updateDisplay() {
  static int lastPage = -1;
  if (showPage != lastPage) {
    lcd.clear();
    lastPage = showPage;
  }

  if (showPage == 0) {
    displayTempHum();
  } else if (showPage == 1) {
    displayGasStatus();
  } else if (showPage == 2) {
    displaySensorSource();
  } else if (showPage == 3) {
    displayFumigationStatus();
  }
  showPage = (showPage + 1) % 4;
}

void displayTempHum() {
  lcd.setCursor(0, 0);
  lcd.print("T:");
  lcd.print(temperature, 1);
  lcd.print((char)223);
  lcd.print("C SP:");
  lcd.print(tempSP, 0);
  
  lcd.setCursor(0, 1);
  lcd.print("H:");
  lcd.print(humidity, 1);
  lcd.print("% SP:");
  lcd.print(humSP, 0);
  
  // Add night mode indicator at bottom right
  lcd.setCursor(13, 1);
  lcd.print(nightMode ? "N" : " ");
}

void displayGasStatus() {
  lcd.setCursor(0, 0);
  if (emptyGasCount == 0) {
    lcd.print("All Gases FULL ");
    lcd.setCursor(0, 1);
    lcd.print("RS485 Active   ");
  } else {
    lcd.print("Empty: ");
    lcd.print(emptyGasCount);
    lcd.print("        ");
    lcd.setCursor(0, 1);
    
    // Display gas name with night mode indicator
    String displayLine = emptyGasList[emptyGasIndex];
    if (displayLine.length() > 13) {
      displayLine = displayLine.substring(0, 13);
    }
    lcd.print(displayLine);
    
    // Fill remaining space and add night mode indicator
    for (int i = displayLine.length(); i < 15; i++) {
      lcd.print(' ');
    }
    lcd.print(nightMode ? "N" : " ");
    
    static int pageCount = 0;
    if (++pageCount >= 2) {
      pageCount = 0;
      if (emptyGasCount > 0) {
        emptyGasIndex = (emptyGasIndex + 1) % emptyGasCount;
      }
    }
  }
}

void displaySensorSource() {
  lcd.setCursor(0, 0);
  lcd.print("Sensor Source:");
  lcd.setCursor(0, 1);
  if (xyMd03SensorError) {
    lcd.print("SHT31 (Backup) ");
  } else {
    lcd.print("XY-MD03 (Main) ");
  }
  
  // Add night mode indicator at bottom right
  lcd.setCursor(15, 1);
  lcd.print(nightMode ? "N" : " ");
}

void displayFumigationStatus() {
  lcd.setCursor(0, 0);
  lcd.print("Fumigation: ");
  lcd.print(fumigationMode ? "ON " : "OFF");
  
  lcd.setCursor(0, 1);
  if (fumigationMode) {
    unsigned long remaining = (fumigationDuration - (millis() - fumigationStartTime)) / 60000;
    lcd.print("Time left: ");
    lcd.print(remaining);
    lcd.print("min");
  } else {
    lcd.print("Ready         ");
  }
  
  // Add night mode indicator at bottom right (position 15)
  lcd.setCursor(15, 1);
  lcd.print(nightMode ? "N" : " ");
}

void sendStatusResponseSerial() {
  Serial.println("\n===== SLAVE STATUS =====");
  Serial.print("Temperature: "); Serial.print(temperature, 1); Serial.println("°C");
  Serial.print("Humidity: "); Serial.print(humidity, 1); Serial.println("%");
  Serial.print("Temp SP: "); Serial.print(tempSP); Serial.println("°C");
  Serial.print("Hum SP: "); Serial.print(humSP); Serial.println("%");
  Serial.print("Night Mode: "); Serial.println(nightMode ? "ON" : "OFF");
  Serial.print("Active Sensor: "); 
  Serial.println(xyMd03SensorError ? "SHT31 (Backup)" : "XY-MD03 (Primary)");
  Serial.print("Empty Gas Count: "); Serial.println(emptyGasCount);
  
  Serial.print("Fumigation Mode: ");
  Serial.println(fumigationMode ? "ON" : "OFF");
  if (fumigationMode) {
    unsigned long remaining = (fumigationDuration - (millis() - fumigationStartTime)) / 60000;
    Serial.print("Time remaining: ");
    Serial.print(remaining);
    Serial.println(" minutes");
  }
  
  Serial.println("Relay States:");
  for (int i = 0; i < 10; i++) {
    Serial.print("  Relay "); Serial.print(i+1); 
    Serial.print(": "); 
    Serial.println(relayStates[i] ? "ON" : "OFF");
  }
  
  Serial.println("LED States:");
  for (int i = 0; i < 10; i++) {
    Serial.print("  LED "); Serial.print(i+1); 
    Serial.print(": "); 
    Serial.println(lightIntensity[i]);
  }
  
  Serial.println("Empty Gases:");
  for (int i = 0; i < emptyGasCount; i++) {
    Serial.print("  "); Serial.println(emptyGasList[i]);
  }
  Serial.println("=========================");
}

void debugCommunication() {
  static unsigned long lastDebugTime = 0;
  if (millis() - lastDebugTime >= 5000) {
    lastDebugTime = millis();
    Serial.println("=== SYSTEM DEBUG ===");
    Serial.print("Current Temp SP: "); Serial.println(tempSP);
    Serial.print("Current Hum SP: "); Serial.println(humSP);
    Serial.print("RS485 Buffer: "); Serial.println(receivedString);
    Serial.print("ESP32 Buffer: "); Serial.println(esp32Command);
    Serial.print("USB Buffer: "); Serial.println(usbCommand);
    Serial.print("Setpoints Changed: "); Serial.println(setpointsChanged ? "YES" : "NO");
    Serial.print("Active Sensor: "); 
    Serial.println(xyMd03SensorError ? "SHT31 (Backup)" : "XY-MD03 (Primary)");
    Serial.print("Fumigation Mode: "); Serial.println(fumigationMode ? "ON" : "OFF");
    
    if (fumigationMode) {
      unsigned long remaining = (fumigationDuration - (millis() - fumigationStartTime)) / 60000;
      Serial.print("Fumigation Time Left: "); Serial.print(remaining); Serial.println(" minutes");
    }
    
    Serial.print("Relay States: ");
    for (int i = 0; i < 10; i++) {
      Serial.print(relayStates[i] ? "ON " : "OFF ");
    }
    Serial.println();
    
    Serial.print("LED States: ");
    for (int i = 0; i < 10; i++) {
      Serial.print(lightIntensity[i]);
      Serial.print(" ");
    }
    Serial.println();
    
    Serial.println("===================");
  }
}

// ===================== RS485 COMMUNICATION FUNCTIONS =====================
void handleRS485Communication() {
  while (rs485Serial.available()) {
    char c = rs485Serial.read();
    
    if (c == '\n') {
      processReceivedData(receivedString);
      receivedString = "";
      lastReceiveTime = millis();
    } else {
      receivedString += c;
      lastReceiveTime = millis();
    }
  }
  
  if (receivedString.length() > 0 && millis() - lastReceiveTime > RECEIVE_TIMEOUT) {
    Serial.print("Timeout, clearing buffer: ");
    Serial.println(receivedString);
    receivedString = "";
  }
}

void processReceivedData(String data) {
  data.trim();
  Serial.print("Received: ");
  Serial.println(data);
  
  if (data.startsWith("TEMP:") || data.indexOf("HUM:") != -1) {
    float receivedTemp = temperature;
    float receivedHum = humidity;
    
    if (data.indexOf("TEMP:") != -1) {
      int start = data.indexOf("TEMP:") + 5;
      int end = data.indexOf(',', start);
      if (end == -1) end = data.length();
      receivedTemp = data.substring(start, end).toFloat();
    }
    
    if (data.indexOf("HUM:") != -1) {
      int start = data.indexOf("HUM:") + 4;
      int end = data.indexOf(',', start);
      if (end == -1) end = data.length();
      receivedHum = data.substring(start, end).toFloat();
    }
    
    temperature = receivedTemp;
    humidity = receivedHum;
    
    sendResponseToMaster();
  }
  else if (data == "STATUS") {
    sendResponseToMaster();
  }
  else if (data == "NIGHT ON") {
    nightMode = true;
    sendResponseToMaster();
  }
  else if (data == "NIGHT OFF") {
    nightMode = false;
    sendResponseToMaster();
  }
  else if (data.startsWith("SETT")) {
    tempSP = constrain(data.substring(4).toFloat(), 15.0, 35.0);
    Serial.print("Temp SP set to: "); Serial.println(tempSP);
    sendResponseToMaster();
  }
  else if (data.startsWith("SETH")) {
    humSP = constrain(data.substring(4).toFloat(), 30.0, 80.0);
    Serial.print("Hum SP set to: "); Serial.println(humSP);
    sendResponseToMaster();
  }
  else if (data.startsWith("GET_SETPOINTS")) {
    sendSetpointsOnly();
  }
  // In slave's processReceivedData():
else if (data.startsWith("FUMIGATION")) {
    // Slave should PROCESS fumigation commands, not send them
    if (data == "FUMIGATION ON") {
        fumigationMode = true;
        fumigationStartTime = millis();
    } else if (data == "FUMIGATION OFF") {
        fumigationMode = false;
    }
    sendResponseToMaster();
}
}

void sendResponseToMaster() {
  digitalWrite(rs485ControlPin, HIGH);
  delay(2);  // Increase to milliseconds for reliable switching
  
  rs485Serial.print("TSP:");
  rs485Serial.print(tempSP, 1);
  rs485Serial.print(",HSP:");
  rs485Serial.print(humSP, 1);
  rs485Serial.print(",NIGHT:");
  rs485Serial.print(nightMode ? "1" : "0");
  rs485Serial.print(",SLAVE_TEMP:");
  rs485Serial.print(temperature, 1);
  rs485Serial.print(",SLAVE_HUM:");
  rs485Serial.print(humidity, 1);
  
  rs485Serial.print(",FUMIGATION:");
  rs485Serial.print(fumigationMode ? "ON" : "OFF");
  if (fumigationMode) {
    rs485Serial.print(",FUM_TIME:");
    rs485Serial.print((fumigationDuration - (millis() - fumigationStartTime)) / 60000);
  }
  
  rs485Serial.println();
  
  rs485Serial.flush();  // Ensure all data is transmitted
  delay(2);  // Allow time for transmission to complete
  digitalWrite(rs485ControlPin, LOW);
  
  Serial.println("Full response sent to master");
}

void sendSetpointsOnly() {
  digitalWrite(rs485ControlPin, HIGH);
  delayMicroseconds(10);
  
  rs485Serial.print("TSP:");
  rs485Serial.print(tempSP, 1);
  rs485Serial.print(",HSP:");
  rs485Serial.print(humSP, 1);
  rs485Serial.println();
  
  delayMicroseconds(10);
  digitalWrite(rs485ControlPin, LOW);
  
  Serial.println("Setpoints sent to master");
}

void sendSensorData() {
  digitalWrite(rs485ControlPin, HIGH);
  delayMicroseconds(10);
  
  rs485Serial.print("SLAVE_TEMP:");
  rs485Serial.print(temperature, 1);
  rs485Serial.print(",SLAVE_HUM:");
  rs485Serial.print(humidity, 1);
  
  rs485Serial.print(",FUMIGATION:");
  rs485Serial.print(fumigationMode ? "ON" : "OFF");
  
  rs485Serial.println();
  
  delayMicroseconds(10);
  digitalWrite(rs485ControlPin, LOW);
  
  Serial.println("Sensor data sent to master");
}