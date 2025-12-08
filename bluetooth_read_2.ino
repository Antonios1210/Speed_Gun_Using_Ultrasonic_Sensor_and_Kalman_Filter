   #include <SPI.h>
#include <SD.h>
#include <SoftwareSerial.h>

const int chipSelect = 10;
// Bluetooth connected to Pin 2 and 3
SoftwareSerial BTSerial(2, 3); // RX, TX
const int greenLED = 8;
const int redLED = 7;

void setup() {
  Serial.begin(9600); // USB Connection
  BTSerial.begin(9600); // Bluetooth Connection
  pinMode(greenLED, OUTPUT);
  pinMode(redLED, OUTPUT);
 
  while (!Serial) { ; }

  if (!SD.begin(chipSelect)) {
    digitalWrite(redLED, HIGH);
    while (1);
  }
  digitalWrite(greenLED, HIGH);
}

void loop() {
  // Listen to the BLUETOOTH serial port
  if (BTSerial.available() > 0) {
   
    // Read until the Master sends the New Line character
    String dataString = BTSerial.readStringUntil('\n');
    dataString.trim(); // Clean up spaces

    if (dataString.length() > 0) {
      File dataFile = SD.open("datalog.txt", FILE_WRITE);

      if (dataFile) {
        dataFile.println(dataString);
        dataFile.close();
       
        // Show on computer monitor that it worked
        Serial.print("Received & Saved: ");
        Serial.println(dataString);

      } else {
        Serial.println("Error opening datalog.txt");
      }
    }
  }
}