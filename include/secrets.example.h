/*
 * secrets.example.h - copy this file to include/secrets.h and edit it.
 * include/secrets.h is git-ignored, so your credentials are never committed.
 */
#ifndef SECRETS_H
#define SECRETS_H

// Wi-Fi: the ESP8266 only supports 2.4 GHz networks (a phone hotspot works).
const char* WIFI_SSID     = "your-hotspot-name";
const char* WIFI_PASSWORD = "your-hotspot-password";

// MQTT broker the robot and the Python bridge both connect to.
const char* MQTT_HOST      = "broker.example.com";
const int   MQTT_PORT      = 1883;
const char* MQTT_USER      = "";
const char* MQTT_PASS      = "";
const char* MQTT_CLIENT_ID = "RobotESP01";

#endif  // SECRETS_H
