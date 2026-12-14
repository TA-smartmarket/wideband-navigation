#include "network_position_provider.hpp"
#include "navigation/logging.hpp"
#include "navigation/time_utils.hpp"
#include "wifi_setup.hpp"

#include <cstdio>
#include <cstring>
#include <ctime>
#include <new>

#include <HTTPClient.h>
#include <WiFi.h>

#if NAVIGATION_POSITION_TRANSPORT == 2
#include <PubSubClient.h>
#if NAVIGATION_MQTT_USE_TLS
#include "mqtt_root_ca.hpp"
#endif
#endif

namespace firmware {

namespace {

constexpr uint32_t kHttpPollIntervalMs = 100;   // 10 Hz pull target
constexpr uint32_t kWiFiConnectTimeoutMs = 8000;
constexpr uint32_t kMqttReconnectIntervalMs = 5000;
constexpr nav::FrameTransform kUwbFrame{NAVIGATION_UWB_ROTATION_DEG,
                                        NAVIGATION_UWB_ROOM_WIDTH_M,
                                        NAVIGATION_UWB_ROOM_DEPTH_M};
static_assert(NAVIGATION_UWB_ROTATION_DEG == 0 || NAVIGATION_UWB_ROTATION_DEG == 90 ||
              NAVIGATION_UWB_ROTATION_DEG == 180 || NAVIGATION_UWB_ROTATION_DEG == 270,
              "NAVIGATION_UWB_ROTATION_DEG must be 0, 90, 180 or 270");

}  // namespace

// ---------------------------------------------------------------------------
// HTTP pull provider
// ---------------------------------------------------------------------------

HttpPositionProvider::HttpPositionProvider(const char* server_url,
                                           const char* expected_trolley_id)
    : parser_(expected_trolley_id) {
    nav::copyBounded(server_url_, sizeof(server_url_), server_url);
    parser_.setFrameTransform(kUwbFrame);
}

bool HttpPositionProvider::ensureWifi() {
    if (WiFi.status() == WL_CONNECTED) {
        wifi_connected_ = true;
        return true;
    }
    wifi_connected_ = false;
    if (!wifiSetup().hasCredentials()) {
        return false;  // no credentials configured
    }
    WiFi.mode(WIFI_STA);
    WiFi.begin(wifiSetup().ssid(), wifiSetup().password());
    const uint32_t started = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - started < kWiFiConnectTimeoutMs) {
        delay(50);
    }
    wifi_connected_ = (WiFi.status() == WL_CONNECTED);
    return wifi_connected_;
}

bool HttpPositionProvider::fetchOnce() {
    if (!ensureWifi()) {
        return false;
    }
    // Compose the endpoint: server_url + "/api/v1/navigation/position".
    char url[128] = {};
    std::snprintf(url, sizeof(url), "%s/api/v1/navigation/position", server_url_);

    HTTPClient http;
    http.setTimeout(500);
    if (!http.begin(url)) {
        return false;
    }
    const int code = http.GET();
    if (code != HTTP_CODE_OK) {
        http.end();
        return false;
    }
    const String body = http.getString();
    http.end();
    if (body.isEmpty()) {
        return false;
    }
    return parser_.feed(body.c_str(), body.length());
}

bool HttpPositionProvider::poll(nav::PositionMeasurement& out, uint64_t now_ms) {
    // Drain a previously fetched sample first.
    if (parser_.poll(out, now_ms)) {
        return true;
    }
    const uint32_t now = millis();
    if (now - last_attempt_ms_ < kHttpPollIntervalMs) {
        return false;
    }
    last_attempt_ms_ = now;
    if (!fetchOnce()) {
        return false;
    }
    return parser_.poll(out, nav::monotonicMillis());  // the request took time
}

// ---------------------------------------------------------------------------
// MQTT subscribe provider
// ---------------------------------------------------------------------------

#if NAVIGATION_POSITION_TRANSPORT == 2

namespace {

/// Single global instance so the PubSubClient callback (a plain function) can
/// reach the provider that owns it.
MqttPositionProvider* g_mqtt_provider = nullptr;

void mqttMessageCallback(char* topic, byte* payload, unsigned int length) {
    (void)topic;
    if (g_mqtt_provider != nullptr) {
        g_mqtt_provider->onMessage(reinterpret_cast<const char*>(payload), length);
    }
}

}  // namespace

MqttPositionProvider::MqttPositionProvider(const char* host, uint16_t port,
                                           const char* topic,
                                           const char* expected_trolley_id)
    : parser_(expected_trolley_id) {
    nav::copyBounded(host_, sizeof(host_), host);
    port_ = port;
    nav::copyBounded(topic_, sizeof(topic_), topic);
    parser_.setFrameTransform(kUwbFrame);
#if NAVIGATION_MQTT_USE_TLS
    transport_.setCACert(kMqttRootCa);
    transport_.setHandshakeTimeout(5);  // seconds
    // Only the certificate check needs the date; samples use RemoteClock.
    configTime(0, 0, "pool.ntp.org", "time.google.com", "time.cloudflare.com");
#endif
    auto* client = new (std::nothrow) PubSubClient(transport_);
    if (client != nullptr) {
        client->setCallback(mqttMessageCallback);
        client->setBufferSize(1024);
        client->setSocketTimeout(1);
        client_ = client;
        g_mqtt_provider = this;
    }
}

MqttPositionProvider::~MqttPositionProvider() {
    if (g_mqtt_provider == this) {
        g_mqtt_provider = nullptr;
    }
    auto* client = static_cast<PubSubClient*>(client_);
    delete client;
    client_ = nullptr;
}

bool MqttPositionProvider::ensureWifi() {
    if (WiFi.status() == WL_CONNECTED) {
        wifi_connected_ = true;
        return true;
    }
    wifi_connected_ = false;
    if (!wifiSetup().hasCredentials()) {
        return false;
    }
    WiFi.mode(WIFI_STA);
    WiFi.begin(wifiSetup().ssid(), wifiSetup().password());
    const uint32_t started = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - started < kWiFiConnectTimeoutMs) {
        delay(50);
    }
    wifi_connected_ = (WiFi.status() == WL_CONNECTED);
    return wifi_connected_;
}

void MqttPositionProvider::ensureConnected() {
    auto* client = static_cast<PubSubClient*>(client_);
    if (client == nullptr || client->connected()) {
        return;
    }
    // Without this pause a refused login would be retried on every 20 ms poll.
    const uint32_t now = millis();
    if (last_attempt_ms_ != 0 && now - last_attempt_ms_ < kMqttReconnectIntervalMs) {
        return;
    }
    last_attempt_ms_ = now;
    if (!ensureWifi()) {
        return;
    }
#if NAVIGATION_MQTT_USE_TLS
    if (std::time(nullptr) < 1700000000) {
        NAV_LOG_WARN("POS", "waiting for NTP time before the TLS handshake");
        return;
    }
#endif
    client->setServer(host_, port_);
    char client_id[48] = {};
    std::snprintf(client_id, sizeof(client_id), "%s-position", TROLLEY_ID);
    const bool login = NAVIGATION_MQTT_USERNAME[0] != '\0';
    const bool connected = login
        ? client->connect(client_id, NAVIGATION_MQTT_USERNAME, NAVIGATION_MQTT_PASSWORD)
        : client->connect(client_id);
    if (connected && client->subscribe(topic_, 0)) {
        NAV_LOG_INFO("POS", "subscribed to '%s'", topic_);
    } else {
        // state 4/5 = broker refused the login, -2 = no TCP/TLS connection
        NAV_LOG_WARN("POS", "position broker connect failed, state %d", client->state());
    }
}

void MqttPositionProvider::onMessage(const char* payload, unsigned int length) {
    parser_.feed(payload, static_cast<std::size_t>(length));
}

bool MqttPositionProvider::poll(nav::PositionMeasurement& out, uint64_t now_ms) {
    auto* client = static_cast<PubSubClient*>(client_);
    if (client == nullptr) {
        return false;
    }
    ensureConnected();
    if (client->connected()) {
        client->loop();  // dispatch any queued callback(s)
    }
    (void)now_ms;
    return parser_.poll(out, nav::monotonicMillis());  // connecting may have waited
}

#endif  // NAVIGATION_POSITION_TRANSPORT == 2

}  // namespace firmware
