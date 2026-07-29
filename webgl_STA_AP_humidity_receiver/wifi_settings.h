#ifndef WIFI_SETTINGS_H
#define WIFI_SETTINGS_H

#include <WiFi.h>
#include <AsyncUDP.h>
#include <ESPAsyncWebServer.h>
#include <esp_wifi.h>

// AP settings
static const char* ap_ssid = "voltage2";
static const char* ap_password = "irrolling12";

// STA settings (to connect to local network)
static const char* sta_ssid = "your_local_wifi";
static const char* sta_password = "your_local_password";
static const uint8_t channel = 1;
static const bool hidden = 0;
static const uint8_t max_connection = 8; // 4 connections for less memory. 8 max.
static const uint16_t beacon_interval = 500;

static const uint16_t multicastPort = 5683;
static const IPAddress multicastIP(224,0,1,187);

#endif
