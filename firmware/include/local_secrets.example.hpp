// Copy this file to local_secrets.hpp, then set values for this computer.
// local_secrets.hpp is ignored by Git.
#pragma once

#define NAVIGATION_WIFI_SSID "YOUR_WIFI_SSID"
#define NAVIGATION_WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
#define NAVIGATION_SETUP_AP_PASSWORD ""
#define NAVIGATION_MQTT_HOST "192.168.0.100"
#define NAVIGATION_MQTT_PORT 1883
#define NAVIGATION_MQTT_USE_TLS 0
#define NAVIGATION_ENABLE_MQTT_TELEMETRY 1
// Position from the UWB server: 0 = UART, 1 = HTTP pull, 2 = MQTT push.
// Online server: host "103-155-224-184.sslip.io" (the name, not the IP), port
// 8883, TLS 1, transport 2, plus the broker login below.
#define NAVIGATION_POSITION_TRANSPORT 0
// Turn the UWB room (6 x 9 m) onto config/map.json (9 x 6 m): 90 or 270,
// depending on how the anchors were placed. Check on site before driving.
#define NAVIGATION_UWB_ROTATION_DEG 0
// Enables only motor.manual, navigation.stop, estop and estop.reset from the
// trolley MQTT command topic. Use only on a protected laboratory LAN.
#define NAVIGATION_ENABLE_MQTT_CONTROL 0
// Set to 0 for a telemetry-only bench image with motor outputs inhibited.
// Production STEP generation must use an ISR that contains no float math.
#define NAVIGATION_ENABLE_STEPPER_TIMER 1

// Leave empty only on an isolated development LAN. If Mosquitto authentication
// is enabled, set both fields.
#define NAVIGATION_MQTT_USERNAME ""
#define NAVIGATION_MQTT_PASSWORD ""
