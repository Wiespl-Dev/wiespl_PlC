// Receiver Code
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <SoftwareSerial.h>
 
// Define the pins for the MAX485
#define DE 3
#define RE 2
 
// Create a SoftwareSerial object to communicate with the MAX485
SoftwareSerial RS485Serial(10, 11); // RX, TX
 
// Set the LCD address to 0x27 for a 16 chars and 2 line display
LiquidCrystal_I2C lcd(0x27, 16, 2);
 
void setup() {
  // Initialize the serial communication
  Serial.begin(9600);
  RS485Serial.begin(9600);
 
  // Initialize the LCD
  lcd.init();
  lcd.backlight();
 
  // Set the DE and RE pins as outputs
  pinMode(DE, OUTPUT);
  pinMode(RE, OUTPUT);
 
  // Set DE and RE low to enable receiving mode
  digitalWrite(DE, LOW);
  digitalWrite(RE, LOW);
 
  // Print a message to the LCD.
  lcd.setCursor(0, 0);
  lcd.print("Waiting for data");
}
 
void loop() {
  if (RS485Serial.available()) {
    // Read the received data
    String receivedData = RS485Serial.readStringUntil('\n');
 
    // Print the received data to the serial monitor
    Serial.print("Data received: ");
    Serial.println(receivedData);
 
    // Extract temperature and humidity from the received data
    int tempIndex = receivedData.indexOf("T:");
    int humIndex = receivedData.indexOf("H:");
    
    if (tempIndex >= 0 && humIndex >= 0) {
      float temperature = receivedData.substring(tempIndex + 2, receivedData.indexOf(',', tempIndex)).toFloat();
      float humidity = receivedData.substring(humIndex + 2).toFloat();
 
      // Display the temperature and humidity on the LCD
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Temp: ");
      lcd.print(temperature);
      lcd.print(" C");
      lcd.setCursor(0, 1);
      lcd.print("Humi: ");
      lcd.print(humidity);
      lcd.print(" %");
 
      // Print a successful message
      Serial.println("Data successfully received and displayed.");
    }
  }
}