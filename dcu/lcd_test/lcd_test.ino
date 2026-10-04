/*
  Standalone LCD test for the DCU 20x4 I2C display.

  Upload this sketch with the LCD adapter connected. Open Serial Monitor at
  9600 baud. The sketch reports startup and displays text on all four rows.
  This tests the LCD and LiquidCrystal_I2C library without starting CAN.
*/

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

const uint8_t LCD_I2C_ADDRESS = 0x27;
const uint8_t LCD_COLUMNS = 20;
const uint8_t LCD_ROWS = 4;

LiquidCrystal_I2C lcd(LCD_I2C_ADDRESS, LCD_COLUMNS, LCD_ROWS);

void setup() {
  Serial.begin(9600);
  Wire.begin();

  Serial.println("Initializing LCD at 0x27...");
  lcd.init();
  lcd.backlight();
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("LCD test passed");
  lcd.setCursor(0, 1);
  lcd.print("Address: 0x27");
  lcd.setCursor(0, 2);
  lcd.print("20 columns x 4 rows");
  lcd.setCursor(0, 3);
  lcd.print("Library init works");

  Serial.println("LCD test text sent");
}

void loop() {
  // Keep the test display unchanged.
}
