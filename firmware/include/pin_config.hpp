// GPIO / peripheral pin assignment for the ESP32-S3 DevKitC-1.
//
// These are *assumptions* documented in docs/esp32_firmware.md: any pin can be
// changed here without touching the navigation code.  Pins are chosen to avoid
// the ESP32-S3 flash/PSRAM pins (26-32) and the native USB pins (19/20) used by
// the console.
#pragma once

// --- H-bridge motor driver (e.g. TB6612FNG / L298N / DRV8833) ---------------
//
// Two driven wheels, one H-bridge channel each.  PWM uses the ESP32 LEDC
// peripheral; IN1/IN2 select the direction.

struct MotorPins {
    int left_pwm;
    int left_in1;
    int left_in2;

    int right_pwm;
    int right_in1;
    int right_in2;
};

/// Wheel sides are defined while facing the trolley's physical forward direction.
inline constexpr MotorPins kMotorPins{
    /*left_pwm=*/7,
    /*left_in1=*/15,
    /*left_in2=*/16,
    /*right_pwm=*/4,
    /*right_in1=*/5,
    /*right_in2=*/6,
};

// --- LEDC PWM configuration -------------------------------------------------
inline constexpr int kPwmFrequencyHz = 20000;  // above audible range
inline constexpr int kPwmResolutionBits = 10;  // 0..1023 duty
inline constexpr int kLeftPwmChannel = 0;
inline constexpr int kRightPwmChannel = 1;

// --- TB6600 STEP / DIR / ENABLE interface -----------------------------------
//
// Each TB6600-class driver needs three isolated logic inputs:
//
//   STEP : one pulse per microstep; frequency sets the speed
//   DIR  : logic level selects the direction (set before the pulse train)
//   EN   : enable polarity depends on the actual TB6600 wiring
//
// IMPORTANT: GPIO numbers and enable polarity below are placeholders retained
// only to keep a compileable default.  They MUST be verified against the real
// ESP32-S3 board, the TB6600 PUL/DIR/ENA wiring, and any level-shifting circuit
// before power is applied to a motor.  Do not use the values as a wiring guide.

struct StepperPins {
    int step;
    int dir;
    int enable;  // polarity is configured by kStepperEnableActiveLow
};

/// Swap paired motor/encoder sides after operator reported reversed left/right turns.
inline constexpr StepperPins kStepperPinsLeft{
    /*step=*/7,
    /*dir=*/15,
    /*enable=*/16,
};
inline constexpr StepperPins kStepperPinsRight{
    /*step=*/4,
    /*dir=*/5,
    /*enable=*/6,
};

/// TODO: VERIFY WITH REAL HARDWARE.  Set according to the chosen TB6600 input
/// wiring; many boards are wired active-low, but that is not universal.
inline constexpr bool kStepperEnableActiveLow = true;

/// STEP pulse generator base frequency.  One timer tick emits at most one pulse
/// per axis, so `stepper.max_step_rate_hz` must not exceed this value.
inline constexpr uint32_t kStepperTimerBaseHz = 20000;

/// Leave the drivers enabled when both axes are idle, so the motors hold their
/// position.  Holding torque is not equivalent to available moving torque.
inline constexpr bool kStepperHoldWhenIdle = true;

// --- AS5600 wheel encoders --------------------------------------------------
// Both AS5600 devices have fixed address 0x36, so each one uses a separate
// ESP32-S3 I2C controller. These assignments remain provisional until checked
// against the exact N16R8 DevKitC-1 board and wiring harness.
// Keep each encoder paired with its motor when correcting physical side labels.
inline constexpr int kLeftEncoderSda = 8;
inline constexpr int kLeftEncoderScl = 9;
inline constexpr int kRightEncoderSda = 17;
inline constexpr int kRightEncoderScl = 18;
inline constexpr uint32_t kEncoderI2cFrequencyHz = 100000;
inline constexpr uint8_t kAs5600Address = 0x36;

// --- Status LED / buzzer (optional operator feedback) -----------------------
inline constexpr int kStatusLedPin = 2;  // onboard RGB LED data pin on many boards
inline constexpr int kBuzzerPin = 10;
inline constexpr bool kHasStatusLed = true;
inline constexpr bool kHasBuzzer = false;

// --- Position source --------------------------------------------------------
//
// The real UWB/EKF subsystem is expected on UART1 (or over Wi-Fi in a later
// revision).  The default development build reads mock JSON lines from the
// console UART instead, so these pins stay unused until integration.
inline constexpr int kUwbUartRxPin = 43;
inline constexpr int kUwbUartTxPin = 44;
inline constexpr uint32_t kUwbUartBaud = 115200;
