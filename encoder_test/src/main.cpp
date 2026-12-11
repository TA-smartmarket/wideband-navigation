#include <Arduino.h>
#include <Wire.h>
#include "pin_config.hpp"

// Diagnostic only: no motor timer, STEP pulses, Wi-Fi or navigation code.
TwoWire leftBus(0), rightBus(1);

constexpr int unwrap(int delta) {
    return delta > 2048 ? delta - 4096 : delta < -2048 ? delta + 4096 : delta;
}
static_assert(unwrap(5 - 4090) == 11 && unwrap(4090 - 5) == -11);
static_assert(unwrap(123 - 100) == 23 && unwrap(100 - 123) == -23);

struct Encoder {
    TwoWire& bus;
    const char* side;
    bool started{false}, readOk{false}, tracking{false};
    uint8_t status{0}, agc{0};
    uint16_t raw{0}, magnitude{0}, previous{0};
    uint32_t previousUs{0}, errors{0}, weak{0}, strong{0}, missing{0}, gaps{0};
    int64_t counts{0};
    float rpm{0};
};
Encoder left{leftBus, "KIRI"}, right{rightBus, "KANAN"};

bool readBytes(TwoWire& bus, uint8_t reg, uint8_t* bytes, uint8_t size) {
    bus.beginTransmission(kAs5600Address);
    bus.write(reg);
    if (bus.endTransmission(false) != 0)
        return false;
    if (bus.requestFrom(kAs5600Address, size_t(size), true) != size)
        return false;
    for (uint8_t i = 0; i < size; ++i)
        bytes[i] = bus.read();
    return true;
}

const char* condition(const Encoder& e) {
    if (!e.readOk)
        return "I2C_ERROR";
    if (!(e.status & 0x20))
        return "MAGNET_TIDAK_TERDETEKSI";
    if ((e.status & 0x18) == 0x18)
        return "PERINGATAN_ML_MH";
    if (e.status & 0x10)
        return "MAGNET_LEMAH";
    if (e.status & 0x08)
        return "MAGNET_KUAT";
    return "OK";
}

void sample(Encoder& e) {
    uint8_t data[3] = {}, status = 0, angle[2] = {};
    // AGC + magnitude are adjacent at 0x1A..0x1C; RAW_ANGLE at 0x0C..0x0D.
    e.readOk = e.started && readBytes(e.bus, 0x0B, &status, 1) && readBytes(e.bus, 0x0C, angle, 2) &&
               readBytes(e.bus, 0x1A, data, 3);
    const uint32_t now = micros();
    if (!e.readOk) {
        ++e.errors;
        e.tracking = false;
        e.rpm = 0;
        return;
    }
    e.status = status;
    e.raw = ((uint16_t(angle[0]) << 8) | angle[1]) & 0x0FFF;
    e.agc = data[0];
    e.magnitude = ((uint16_t(data[1]) << 8) | data[2]) & 0x0FFF;
    if (!(status & 0x20))
        ++e.missing;
    if (status & 0x10)
        ++e.weak;
    if (status & 0x08)
        ++e.strong;
    const bool valid = (status & 0x20) && !(status & 0x18);
    const uint32_t dt = now - e.previousUs;
    if (valid && e.tracking && dt > 0 && dt <= 100000) {
        const int delta = unwrap(int(e.raw) - int(e.previous));
        e.counts += delta;
        e.rpm = float(delta) * 60000000.0f / (4096.0f * float(dt));
    } else {
        if (e.tracking && dt > 100000)
            ++e.gaps;
        e.rpm = 0;
    }
    // Resume from a new baseline after bad samples; missing travel is not reconstructed.
    e.tracking = valid;
    e.previous = e.raw;
    e.previousUs = now;
}

void printHeader() {
    Serial.println(
        "ms,side,read_ok,status,md,ml,mh,raw,angle_deg,agc,magnitude,rpm,counts,revs,i2c_errors,weak_samples,strong_"
        "samples,missing_samples,gaps,condition");
}

void printEncoder(const Encoder& e, uint32_t now) {
    Serial.printf("%lu,%s,%d,%u,%d,%d,%d,%u,%.2f,%u,%u,%.3f,%lld,%.6f,%lu,%lu,%lu,%lu,%lu,%s\n", (unsigned long)now,
                  e.side, e.readOk, e.status, !!(e.status & 0x20), !!(e.status & 0x10), !!(e.status & 0x08), e.raw,
                  e.raw * 360.0f / 4096.0f, e.agc, e.magnitude, e.rpm, (long long)e.counts, double(e.counts) / 4096.0,
                  (unsigned long)e.errors, (unsigned long)e.weak, (unsigned long)e.strong, (unsigned long)e.missing,
                  (unsigned long)e.gaps, condition(e));
}

void setup() {
    // Hold STEP low and EN inactive using the project's centralized assignments.
    for (const auto pins : {kStepperPinsLeft, kStepperPinsRight}) {
        digitalWrite(pins.step, LOW);
        pinMode(pins.step, OUTPUT);
        digitalWrite(pins.enable, kStepperEnableActiveLow ? HIGH : LOW);
        pinMode(pins.enable, OUTPUT);
    }
    Serial.begin(115200);
    left.started = leftBus.begin(kLeftEncoderSda, kLeftEncoderScl, kEncoderI2cFrequencyHz);
    right.started = rightBus.begin(kRightEncoderSda, kRightEncoderScl, kEncoderI2cFrequencyHz);
    leftBus.setTimeOut(10);
    rightBus.setTimeOut(10);
    Serial.println("# ENCODER_TEST_V1; encoder only; z=reset counts/counters; h=CSV header");
    printHeader();
}

void loop() {
    while (Serial.available()) {
        const char c = Serial.read();
        if (c == 'z' || c == 'Z') {
            for (auto* e : {&left, &right}) {
                e->counts = 0;
                e->errors = e->weak = e->strong = e->missing = e->gaps = 0;
                e->tracking = false;
                e->rpm = 0;
            }
            Serial.println("# RESET: counts/counters zero; next good sample establishes baseline");
        }
        if (c == 'h' || c == 'H')
            printHeader();
    }
    static uint32_t lastSample = 0, lastPrint = 0;
    const uint32_t now = millis();
    if (now - lastSample >= 20) {
        lastSample = now;
        sample(left);
        sample(right);
    }
    if (now - lastPrint >= 100) {
        lastPrint = now;
        printEncoder(left, now);
        printEncoder(right, now);
    }
    delay(1);
}
