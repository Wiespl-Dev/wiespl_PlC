#include <WiFi.h>
#include <WiFiClient.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <SoftwareSerial.h>

// WiFi credentials
const char* ssid = "TP-Link_8724";
const char* password = "23702844";

WebServer server(80);
SoftwareSerial megaSerial(16, 17); // RX, TX pins for Mega communication

// Sensor data storage
float temperature = 0.0;
float humidity = 0.0;
int emptyGasCount = 0;
String emptyGases[10]; // Array to store empty gas names
bool fumigationActive = false;
int fumigationTimeLeft = 0;
unsigned long lastSensorUpdate = 0;
const unsigned long SENSOR_UPDATE_INTERVAL = 5000;

// Mega communication
String megaResponse = "";
unsigned long lastMegaResponseTime = 0;
const unsigned long MEGA_RESPONSE_TIMEOUT = 1000;

// Fumigation command state
String pendingFumigationCommand = "";
unsigned long lastFumigationCommandTime = 0;
const unsigned long FUMIGATION_COMMAND_TIMEOUT = 2000;

void setup() {
  Serial.begin(115200);
  megaSerial.begin(9600);
  
  // Initialize empty gases array
  for (int i = 0; i < 10; i++) {
    emptyGases[i] = "";
  }
  
  // Connect to WiFi
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(1000);
    Serial.println("Connecting to WiFi...");
  }
  
  Serial.println("WiFi connected");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  // Setup web server routes
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/command", HTTP_POST, handleCommand);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/sensor-data", HTTP_GET, handleSensorData);
  server.on("/api/gas-status", HTTP_GET, handleGasStatus);
  
  // Enable CORS
  server.onNotFound([]() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    server.sendHeader("Access-Control-Allow-Headers", "Origin, Content-Type, Accept");
    server.send(404, "text/plain", "Not Found");
  });

  server.begin();
  Serial.println("HTTP server started");
}

void loop() {
  server.handleClient();
  
  // Check for responses from Mega
  checkMegaResponses();
  
  // Periodically request sensor data from Mega
  requestSensorDataFromMega();
  
  // Handle pending fumigation commands with timeout
  handlePendingFumigationCommand();
}

void handlePendingFumigationCommand() {
  if (pendingFumigationCommand.length() > 0 && 
      millis() - lastFumigationCommandTime > FUMIGATION_COMMAND_TIMEOUT) {
    Serial.print("Fumigation command timeout: ");
    Serial.println(pendingFumigationCommand);
    pendingFumigationCommand = "";
  }
}

void requestSensorDataFromMega() {
  static unsigned long lastRequestTime = 0;
  
  if (millis() - lastRequestTime >= SENSOR_UPDATE_INTERVAL) {
    lastRequestTime = millis();
    
    // Request sensor data from Mega
    megaSerial.println("GET_SENSORS");
    Serial.println("Requested sensor data from Mega");
  }
}

void checkMegaResponses() {
  // Read from Mega
  while (megaSerial.available()) {
    char c = megaSerial.read();
    
    // Add character to response buffer
    megaResponse += c;
    
    // Reset timeout when receiving data
    lastMegaResponseTime = millis();
    
    // Check if we have a complete message (ends with newline)
    if (c == '\n') {
      // Process the complete message
      megaResponse.trim(); // Remove any whitespace/newlines
      
      if (megaResponse.length() > 0) {
        Serial.print("Complete Mega response: ");
        Serial.println(megaResponse);
        
        // Process the response
        processMegaResponse(megaResponse);
        
        megaResponse = "";
      }
    }
  }
  
  // Clear buffer if timeout occurs (incomplete message)
  if (megaResponse.length() > 0 && millis() - lastMegaResponseTime > MEGA_RESPONSE_TIMEOUT) {
    Serial.print("Timeout, clearing incomplete buffer: ");
    Serial.println(megaResponse);
    megaResponse = "";
  }
}

void processMegaResponse(String response) {
  // Parse temperature and humidity from Mega
  if (response.indexOf("TEMP:") != -1) {
    // Parse temperature
    int tempStart = response.indexOf("TEMP:") + 5;
    int tempEnd = response.indexOf(',', tempStart);
    if (tempEnd == -1) tempEnd = response.length();
    String tempStr = response.substring(tempStart, tempEnd);
    temperature = tempStr.toFloat();
  }
  
  if (response.indexOf("HUM:") != -1) {
    // Parse humidity
    int humStart = response.indexOf("HUM:") + 4;
    int humEnd = response.indexOf(',', humStart);
    if (humEnd == -1) humEnd = response.length();
    String humStr = response.substring(humStart, humEnd);
    humidity = humStr.toFloat();
  }
  
  // Parse empty gas count
  if (response.indexOf("EMPTY_GASES:") != -1) {
    int countStart = response.indexOf("EMPTY_GASES:") + 12;
    int countEnd = response.indexOf(',', countStart);
    if (countEnd == -1) countEnd = response.length();
    String countStr = response.substring(countStart, countEnd);
    emptyGasCount = countStr.toInt();
  }
  
  // Parse fumigation status
  if (response.indexOf("FUMIGATION:") != -1) {
    int fumStart = response.indexOf("FUMIGATION:") + 11;
    int fumEnd = response.indexOf(',', fumStart);
    if (fumEnd == -1) fumEnd = response.length();
    String fumStatus = response.substring(fumStart, fumEnd);
    fumigationActive = (fumStatus == "1" || fumStatus == "ON" || fumStatus == "STARTED");
  }
  
  // Parse fumigation time left
  if (response.indexOf("FUM_TIME:") != -1) {
    int timeStart = response.indexOf("FUM_TIME:") + 9;
    int timeEnd = response.indexOf(',', timeStart);
    if (timeEnd == -1) timeEnd = response.length();
    String timeStr = response.substring(timeStart, timeEnd);
    fumigationTimeLeft = timeStr.toInt();
  }
  
  // Parse empty gas names
  if (response.indexOf("GASES:") != -1 && emptyGasCount > 0) {
    int gasesStart = response.indexOf("GASES:") + 6;
    String gasesList = response.substring(gasesStart);
    
    // Clear previous gas list
    for (int i = 0; i < 10; i++) {
      emptyGases[i] = "";
    }
    
    // Parse gas names separated by semicolons
    int currentIndex = 0;
    int semicolonPos = gasesList.indexOf(';');
    int startPos = 0;
    
    while (semicolonPos != -1 && currentIndex < 10) {
      emptyGases[currentIndex] = gasesList.substring(startPos, semicolonPos);
      currentIndex++;
      startPos = semicolonPos + 1;
      semicolonPos = gasesList.indexOf(';', startPos);
    }
    
    // Get the last gas name
    if (currentIndex < 10 && startPos < gasesList.length()) {
      emptyGases[currentIndex] = gasesList.substring(startPos);
    }
  }
  
  Serial.print("Updated Data - Temp: ");
  Serial.print(temperature);
  Serial.print("°C, Hum: ");
  Serial.print(humidity);
  Serial.print("%, Empty Gases: ");
  Serial.print(emptyGasCount);
  Serial.print(", Fumigation: ");
  Serial.print(fumigationActive ? "ON" : "OFF");
  if (fumigationActive) {
    Serial.print(", Time left: ");
    Serial.print(fumigationTimeLeft);
    Serial.print(" min");
  }
  Serial.println();
  
  if (emptyGasCount > 0) {
    Serial.println("Empty Gas Cylinders:");
    for (int i = 0; i < emptyGasCount && i < 10; i++) {
      Serial.print("  ");
      Serial.println(emptyGases[i]);
    }
  }
  
  lastSensorUpdate = millis();
}

void handleRoot() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "text/plain", "ESP32 Gateway for Gas Monitoring System");
}

void handleCommand() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  
  if (server.method() == HTTP_OPTIONS) {
    server.send(200, "text/plain", "");
    return;
  }
  
  if (server.hasArg("plain")) {
    String body = server.arg("plain");
    Serial.println("Received command from Flutter: " + body);
    
    DynamicJsonDocument doc(256);
    DeserializationError error = deserializeJson(doc, body);
    
    if (error) {
      server.send(400, "application/json", "{\"error\":\"Invalid JSON\"}");
      return;
    }
    
    String command = doc["command"];
    
    // Check if it's a fumigation command and forward to Mega
    if (command.startsWith("FUMIGATION")) {
      // Format the command properly for Mega
      String formattedCommand = formatFumigationCommand(command);
      Serial.println("Forwarding formatted fumigation command to Mega: " + formattedCommand);
      
      // Send the complete command in one operation
      megaSerial.println(formattedCommand);
      
      // Wait a bit for Mega to process the command
      delay(300);
      
      // Request updated status to get confirmation
      megaSerial.println("GET_SENSORS");
      delay(300);
      checkMegaResponses();
      
      server.send(200, "application/json", 
        "{\"status\":\"success\", \"command\":\"" + command + 
        "\", \"fumigation_active\":" + String(fumigationActive ? "true" : "false") + 
        ", \"time_left\":" + String(fumigationTimeLeft) + "}");
    } else {
      // Forward other commands normally
      megaSerial.println(command);
      server.send(200, "application/json", "{\"status\":\"success\", \"command\":\"" + command + "\"}");
    }
  } else {
    server.send(400, "application/json", "{\"error\":\"No command provided\"}");
  }
}

String formatFumigationCommand(String command) {
  // Ensure the command is properly formatted for Mega
  if (command.startsWith("FUMIGATION START")) {
    // Extract duration and format properly
    int spaceIndex = command.lastIndexOf(' ');
    if (spaceIndex != -1) {
      String duration = command.substring(spaceIndex + 1);
      return "FUMIGATION START " + duration;
    }
  }
  return command;
}

void handleGasStatus() {
  server.sendHeader("Access-Control-Allow-Origin", "*");

  // Request updated data from Mega first
  megaSerial.println("GET_SENSORS");
  delay(300); // allow Mega to reply
  checkMegaResponses();

  // Now send latest data to app
  String jsonResponse = "{\"empty_gas_count\":" + String(emptyGasCount);
  if (emptyGasCount > 0) {
    jsonResponse += ",\"empty_gases\":[";
    for (int i = 0; i < emptyGasCount; i++) {
      if (i > 0) jsonResponse += ",";
      jsonResponse += "\"" + emptyGases[i] + "\"";
    }
    jsonResponse += "]";
  } else {
    jsonResponse += ",\"empty_gases\":[]";
  }
  jsonResponse += "}";
  server.send(200, "application/json", jsonResponse);
}

void handleStatus() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  
  // Request full status from Mega
  megaSerial.println("STATUS");
  
  // Wait for response
  unsigned long startTime = millis();
  bool responseReceived = false;
  
  while (millis() - startTime < 2000 && !responseReceived) {
    checkMegaResponses();
    
    // Check if we have valid data
    if (temperature > 0 || humidity > 0) {
      responseReceived = true;
    }
    
    delay(10);
  }
  
  if (responseReceived) {
    // Send comprehensive response to Flutter app
    String jsonResponse = "{\"temperature\":" + String(temperature, 1) + 
                         ",\"humidity\":" + String(humidity, 1) + 
                         ",\"empty_gas_count\":" + String(emptyGasCount) +
                         ",\"fumigation\":" + String(fumigationActive ? 1 : 0) +
                         ",\"fum_time\":" + String(fumigationTimeLeft);
    
    if (emptyGasCount > 0) {
      jsonResponse += ",\"empty_gases\":[";
      for (int i = 0; i < emptyGasCount; i++) {
        if (i > 0) jsonResponse += ",";
        jsonResponse += "\"" + emptyGases[i] + "\"";
      }
      jsonResponse += "]";
    } else {
      jsonResponse += ",\"empty_gases\":[]";
    }
    
    jsonResponse += "}";
    
    server.send(200, "application/json", jsonResponse);
  } else {
    server.send(408, "application/json", "{\"error\":\"Timeout waiting for Mega response\"}");
  }
}

void handleSensorData() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  
  // Send the latest sensor data to Flutter app
  String jsonResponse = "{\"temperature\":" + String(temperature, 1) + 
                       ",\"humidity\":" + String(humidity, 1) + 
                       ",\"fumigation\":" + String(fumigationActive ? 1 : 0) +
                       ",\"fum_time\":" + String(fumigationTimeLeft) +
                       ",\"timestamp\":" + String(lastSensorUpdate) + "}";
  server.send(200, "application/json", jsonResponse);
}