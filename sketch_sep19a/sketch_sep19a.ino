#include <SoftwareSerial.h>

// ===================== PIN DEFINITIONS =====================
#define MAX485_DE_RE  2    // DE/RE control pin for MAX485
#define RS485_RX_PIN 10    // RS485 RO → Arduino RX
#define RS485_TX_PIN 11    // RS485 DI → Arduino TX

// ===================== RS485 SERIAL =====================
SoftwareSerial rs485Serial(RS485_RX_PIN, RS485_TX_PIN);

// ===================== SETUP =====================
void setup() {
  Serial.begin(9600);         // Debug serial (USB)
  rs485Serial.begin(9600);    // XY-MD03 default baud rate

  pinMode(MAX485_DE_RE, OUTPUT);
  digitalWrite(MAX485_DE_RE, LOW); // Start in receive mode

  Serial.println("XY-MD03 ASCII Command Tester");
  Serial.println("=================================");
  Serial.println("Type 'r' to send READ command");
  Serial.println("Type 'a' to enable AUTO mode");
  Serial.println("Type 's' to STOP auto mode");
  Serial.println("Type 'p' to read PARAM");
  Serial.println("=================================");
}

// ===================== MAIN LOOP =====================
void loop() {
  // Handle user commands from Serial Monitor
  if (Serial.available()) {
    char cmd = Serial.read();

    if (cmd == 'r' || cmd == 'R') {
      sendAsciiCommand("READ");
    } else if (cmd == 'a' || cmd == 'A') {
      sendAsciiCommand("AUTO");
    } else if (cmd == 's' || cmd == 'S') {
      sendAsciiCommand("STOP");
    } else if (cmd == 'p' || cmd == 'P') {
      sendAsciiCommand("PARAM");
    }
  }

  // Continuously check for responses from sensor
  readSensorResponse();
}

// ===================== FUNCTIONS =====================

// Send ASCII command to sensor
void sendAsciiCommand(const char *command) {
  digitalWrite(MAX485_DE_RE, HIGH);  // Enable transmit
  delay(2);

  rs485Serial.print(command);
  rs485Serial.print("\r\n");         // Commands must end with CR+LF
  rs485Serial.flush();

  delay(2);
  digitalWrite(MAX485_DE_RE, LOW);   // Back to receive
  Serial.print("Sent command: ");
  Serial.println(command);
}

// Read and print sensor responses
void readSensorResponse() {
  static String response = "";

  while (rs485Serial.available()) {
    char c = rs485Serial.read();
    if (c == '\n') {
      response.trim();
      if (response.length() > 0) {
        Serial.print("Sensor reply: ");
        Serial.println(response);
      }
      response = ""; // Clear for next line
    } else {
      response += c;
    }
  }
}
