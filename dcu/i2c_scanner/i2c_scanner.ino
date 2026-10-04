/*
  I2C scanner for the DCU Arduino.

  Keep the LCD adapter connected to power, ground, SDA, and SCL, then upload
  this sketch and open Serial Monitor at 9600 baud. Detected device addresses
  are printed every three seconds.
*/

#include <Wire.h>

void setup() {
  Wire.begin();
  Serial.begin(9600);
  while (!Serial) {
    ;
  }
  Serial.println("I2C scanner ready");
}

void loop() {
  byte devicesFound = 0;

  Serial.println("Scanning I2C bus...");
  for (byte address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      Serial.print("Found I2C device at 0x");
      if (address < 0x10) {
        Serial.print('0');
      }
      Serial.println(address, HEX);
      ++devicesFound;
    }
  }

  if (devicesFound == 0) {
    Serial.println("No I2C devices found");
  }
  Serial.println();
  delay(3000);
}
