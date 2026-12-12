#pragma once

#include <Arduino.h>

namespace firmware {

// Setup AP is available only before a Wi-Fi network has been saved.
class WifiSetup {
public:
    void begin();
    void service();
    const char* ssid() const { return ssid_[0] ? ssid_ : fallback_ssid_; }
    const char* password() const { return ssid_[0] ? password_ : fallback_password_; }
    bool hasCredentials() const { return !portal_active_ && ssid()[0] != '\0'; }
private:
    char ssid_[33]{};
    char password_[65]{};
    const char* fallback_ssid_{""};
    const char* fallback_password_{""};
    bool portal_active_{false};
};

WifiSetup& wifiSetup();

}  // namespace firmware
