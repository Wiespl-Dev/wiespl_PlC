#include <SoftwareSerial.h>

#define RX_PIN 10
#define TX_PIN 11
#define DE_RE_PIN 2

SoftwareSerial rs485Serial(RX_PIN, TX_PIN);  // RX, TX

void setup() {
  Serial.begin(9600);          // Debug
  rs485Serial.begin(9600);     // XY-MD03 default baud

  pinMode(DE_RE_PIN, OUTPUT);
  digitalWrite(DE_RE_PIN, LOW);

  Serial.println("XY-MD03 ASCII Command Mode");
}

void loop() {
  // --- Send READ command ---
  digitalWrite(DE_RE_PIN, HIGH);       // Enable transmit
  rs485Serial.print("READ\r\n");       // Send command
  delay(10);
  digitalWrite(DE_RE_PIN, LOW);        // Back to receive mode

  // --- Wait for reply ---
  delay(200);

  String response = "";
  while (rs485Serial.available()) {
    char c = rs485Serial.read();
    response += c;
  }

  if (response.length() > 0) {
    Serial.print("Raw Response: ");
    Serial.println(response);

    // Parse format like "27.4℃,67.7%"
    int commaIndex = response.indexOf(',');
    if (commaIndex > 0) {
      String tempStr = response.substring(0, commaIndex);
      String humStr  = response.substring(commaIndex + 1);

      // Remove non-numeric characters
      tempStr.replace("℃", "");
      humStr.replace("%", "");

      float temperature = tempStr.toFloat();
      float humidity    = humStr.toFloat();

      Serial.print("Temperature: ");
      Serial.print(temperature);
      Serial.print(" °C  |  Humidity: ");
      Serial.print(humidity);
      Serial.println(" %RH");
    }
  }

  delay(2000);  // Query every 2 seconds
}
