#include <WiFi.h>
#include <WebServer.h>

// WiFi credentials
const char* ssid = "TP-Link_8724";
const char* password = "23702844";
// Relay configuration
const int NUM_RELAYS = 13;
const int RELAY_PINS[NUM_RELAYS] = {13, 27, 33, 12, 26, 32, 14, 25, 35, 2, 15, 4, 5};
const unsigned long RELAY_DURATION = 500;
const unsigned long DIAL_DURATION = 1000;

unsigned long relayOffTime[NUM_RELAYS] = {0};
bool relayActive[NUM_RELAYS] = {false};
bool upMode = true; // Default to UP/ON mode

WebServer server(80);

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  // Initialize relays
  for (int i = 0; i < NUM_RELAYS; i++) {
    pinMode(RELAY_PINS[i], OUTPUT);
    digitalWrite(RELAY_PINS[i], HIGH);
    Serial.printf("Relay %d -> GPIO %d\n", i, RELAY_PINS[i]);
  }
  
  // Connect to WiFi with timeout
  Serial.printf("Connecting to WiFi: %s\n", ssid);
  WiFi.begin(ssid, password);
  
  unsigned long startTime = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    
    // Timeout after 20 seconds
    if (millis() - startTime > 20000) {
      Serial.println("\nWiFi connection failed!");
      Serial.println("Please check:");
      Serial.println("1. WiFi credentials");
      Serial.println("2. Router availability");
      Serial.println("3. ESP32 WiFi antenna");
      return;
    }
  }
  
  Serial.println("\nWiFi connected!");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
  
  // Setup server routes
  server.on("/", HTTP_GET, []() {
    server.send(200, "text/plain", "ESP32 Relay Control Ready. Mode: " + String(upMode ? "UP/ON" : "OFF"));
    Serial.println("HTTP: Root endpoint");
  });
  
  server.on("/control", HTTP_GET, []() {
    if (server.hasArg("relay")) {
      int relayNum = server.arg("relay").toInt();
      if (relayNum >= 0 && relayNum <= 9) {
        digitalWrite(RELAY_PINS[relayNum], LOW);
        relayActive[relayNum] = true;
        relayOffTime[relayNum] = millis() + RELAY_DURATION;
        String msg = "Relay " + String(relayNum) + " activated";
        server.send(200, "text/plain", msg);
        Serial.println("HTTP: " + msg);
      } else {
        server.send(400, "text/plain", "Invalid relay number");
      }
    } else {
      server.send(400, "text/plain", "Missing relay parameter");
    }
  });
  
  server.on("/dial", HTTP_GET, []() {
    for (int i = 10; i <= 12; i++) {
      digitalWrite(RELAY_PINS[i], LOW);
      relayActive[i] = true;
      relayOffTime[i] = millis() + DIAL_DURATION;
    }
    server.send(200, "text/plain", "Dial relays activated");
    Serial.println("HTTP: Dial relays activated");
  });

  // New endpoint for UP/ON mode
  server.on("/up", HTTP_GET, []() {
    upMode = true;
    // Turn OFF dial relays (15, 4, 5) when switching to UP mode
    digitalWrite(RELAY_PINS[10], HIGH); // GPIO 15
    digitalWrite(RELAY_PINS[11], HIGH); // GPIO 4
    digitalWrite(RELAY_PINS[12], HIGH); // GPIO 5
    relayActive[10] = false;
    relayActive[11] = false;
    relayActive[12] = false;
    
    server.send(200, "text/plain", "UP/ON mode activated. Dial relays turned OFF.");
    Serial.println("HTTP: UP/ON mode activated");
  });

  // New endpoint for OFF mode
  server.on("/off", HTTP_GET, []() {
    upMode = false;
    // Turn ON dial relays (15, 4, 5) when switching to OFF mode
    digitalWrite(RELAY_PINS[10], LOW); // GPIO 15
    digitalWrite(RELAY_PINS[11], LOW); // GPIO 4
    digitalWrite(RELAY_PINS[12], LOW); // GPIO 5
    relayActive[10] = true;
    relayActive[11] = true;
    relayActive[12] = true;
    // Keep them on indefinitely (until mode changes)
    relayOffTime[10] = ULONG_MAX;
    relayOffTime[11] = ULONG_MAX;
    relayOffTime[12] = ULONG_MAX;
    
    server.send(200, "text/plain", "OFF mode activated. Dial relays turned ON.");
    Serial.println("HTTP: OFF mode activated");
  });
  
  server.on("/status", HTTP_GET, []() {
    String status = "Mode:" + String(upMode ? "UP" : "OFF");
    status += "|IP:" + WiFi.localIP().toString();
    status += "|RSSI:" + String(WiFi.RSSI());
    status += "|DialRelays:" + String(digitalRead(RELAY_PINS[10]) == LOW ? "ON" : "OFF");
    server.send(200, "text/plain", status);
  });
  
  server.onNotFound([]() {
    server.send(404, "text/plain", "Endpoint not found. Available: /control?relay=X, /dial, /up, /off, /status");
    Serial.println("HTTP: Invalid endpoint requested");
  });
  
  server.begin();
  Serial.println("HTTP server started successfully!");
  Serial.println("Available endpoints:");
  Serial.println("  /up - Activate UP mode (turn OFF dial relays)");
  Serial.println("  /off - Activate OFF mode (turn ON dial relays 15,4,5)");
  Serial.println("  /control?relay=X - Control relays 0-9");
  Serial.println("  /dial - Pulse dial relays (1 second)");
  Serial.println("  /status - Get current status");
}

void loop() {
  server.handleClient();
  
  // Only auto-turnoff relays in UP mode or if they're not the dial relays in OFF mode
  for (int i = 0; i < NUM_RELAYS; i++) {
    if (relayActive[i] && millis() >= relayOffTime[i]) {
      // Don't auto-turnoff dial relays in OFF mode
      if (!upMode && i >= 10 && i <= 12) {
        continue; // Keep them on in OFF mode
      }
      digitalWrite(RELAY_PINS[i], HIGH);
      relayActive[i] = false;
    }
  }
  
  delay(10);
}