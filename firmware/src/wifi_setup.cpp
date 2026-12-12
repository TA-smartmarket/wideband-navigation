#include "wifi_setup.hpp"

#include <cstring>

#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>

#include "app_config.hpp"

namespace firmware {
namespace {
WebServer portal(80);
constexpr const char* kPage = R"HTML(<!doctype html><html lang="id"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Smart Trolley Wi-Fi</title><style>body{font:16px sans-serif;max-width:420px;margin:2rem auto;padding:1rem}input,select,button{box-sizing:border-box;width:100%;padding:.7rem;margin:.5rem 0}</style><h1>Smart Trolley Wi-Fi</h1><p>Pilih jaringan 2,4 GHz untuk ESP32. Konfigurasi hanya tersedia sebelum Wi-Fi disimpan.</p><form method="post" action="/save"><label>Jaringan<select name="ssid">)HTML";
}  // namespace

WifiSetup& wifiSetup() { static WifiSetup instance; return instance; }

void WifiSetup::begin() {
    fallback_ssid_ = NAVIGATION_WIFI_SSID;
    fallback_password_ = NAVIGATION_WIFI_PASSWORD;
    Preferences prefs;
    bool force_portal = false;
    if (prefs.begin("trolley-wifi", true)) {
        force_portal = prefs.getBool("force", false);
        const String saved_ssid = prefs.getString("ssid", "");
        const String saved_password = prefs.getString("password", "");
        prefs.end();
        if (saved_ssid.length() <= 32 && saved_password.length() <= 64) {
            saved_ssid.toCharArray(ssid_, sizeof(ssid_));
            saved_password.toCharArray(password_, sizeof(password_));
        }
    }
    if (!force_portal && hasCredentials()) return;

    // A fresh one-time AP password is visible only on the USB console.
    char ap_ssid[32]{};
    char ap_password[20]{};
    const uint64_t mac = ESP.getEfuseMac();
    snprintf(ap_ssid, sizeof(ap_ssid), "SmartTrolley-%04X", static_cast<unsigned>(mac & 0xffffu));
    snprintf(ap_password, sizeof(ap_password), "%08lX%08lX",
             static_cast<unsigned long>(esp_random()), static_cast<unsigned long>(esp_random()));
    if (NAVIGATION_SETUP_AP_PASSWORD[0] != '\0') {
        const size_t configured_length = std::strlen(NAVIGATION_SETUP_AP_PASSWORD);
        if (configured_length >= 8 && configured_length < sizeof(ap_password)) {
            strlcpy(ap_password, NAVIGATION_SETUP_AP_PASSWORD, sizeof(ap_password));
        }
    }
    WiFi.mode(WIFI_AP_STA);
    if (!WiFi.softAP(ap_ssid, ap_password)) return;
    portal.on("/", HTTP_GET, [] {
        String page(kPage);
        const int count = WiFi.scanNetworks();
        for (int i = 0; i < count && i < 40; ++i) {
            const String name = WiFi.SSID(i);
            if (name.indexOf('<') >= 0 || name.indexOf('>') >= 0 || name.indexOf('&') >= 0 || name.indexOf('"') >= 0) continue;
            page += "<option>" + name + "</option>";
        }
        WiFi.scanDelete();
        page += R"HTML(</select></label><label>Kata sandi<input name="password" type="password" maxlength="63" autocomplete="new-password"></label><button>Simpan dan mulai ulang</button></form></html>)HTML";
        portal.send(200, "text/html; charset=utf-8", page);
    });
    portal.on("/save", HTTP_POST, [] {
        const String network = portal.arg("ssid");
        const String secret = portal.arg("password");
        if (network.isEmpty() || network.length() > 32 || secret.length() > 63) {
            portal.send(400, "text/plain", "Invalid Wi-Fi credentials");
            return;
        }
        Preferences prefs;
        if (!prefs.begin("trolley-wifi", false)) {
            portal.send(500, "text/plain", "Storage unavailable");
            return;
        }
        const bool saved = prefs.putString("ssid", network) == network.length() &&
                           prefs.putString("password", secret) == secret.length() &&
                           prefs.putBool("force", false) == 1;
        prefs.end();
        if (!saved) {
            portal.send(500, "text/plain", "Unable to save Wi-Fi");
            return;
        }
        portal.send(200, "text/plain", "Wi-Fi saved. Restarting ESP32.");
        delay(300);
        ESP.restart();
    });
    portal.begin();
    portal_active_ = true;
    Serial.printf("[WIFI] Setup AP: %s, password: %s, open http://192.168.4.1/\n", ap_ssid, ap_password);
}

void WifiSetup::service() {
    if (portal_active_) portal.handleClient();
}

}  // namespace firmware
