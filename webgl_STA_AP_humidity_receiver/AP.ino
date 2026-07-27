#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <ArduinoJson.h>

// ---- WiFi settings ----
const char* ssid = "Dziubym";
const char* password = "Mikigosia1";

// ---- OLED pins ----
#define SDA_PIN 5
#define SCL_PIN 6
U8G2_SSD1306_72X40_ER_F_HW_I2C u8g2(U8G2_R0, /* reset=*/ U8X8_PIN_NONE);

// ---- HTTPS client ----
WiFiClientSecure client;



// ---- Display helper ----
void drawOLEDMessage(const char* msg) {
  u8g2.clearBuffer();
  u8g2.setDrawColor(1);
  u8g2.setFont(u8g2_font_5x8_tr);
  u8g2.drawStr(0, 12, msg);
  u8g2.sendBuffer();
}

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  u8g2.begin();

  drawOLEDMessage("WiFi...");
    WiFi.mode(WIFI_AP);

    bool ok = WiFi.softAP("voltage", "irrolling12");

    Serial.printf("AP started: %d\n", ok);
    Serial.println(WiFi.softAPIP());

  
  drawOLEDMessage("WiFi AP");
  
}

void loop() {
  delay(1000);
  
}
