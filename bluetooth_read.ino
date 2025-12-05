#include <SoftwareSerial.h>

SoftwareSerial bluetoothSerial(0,1);
void setup() {
  // put your setup code here, to run once:
Serial.begin(9600);
bluetoothSerial.begin(9600);
}

void loop() {
  // put your main code here, to run repeatedly:
if (bluetoothSerial.available()) {
  String c =bluetoothSerial.readString();
  Serial.println("Speed(cm/s),Time(s)");
  Serial.println(c);
}
}
