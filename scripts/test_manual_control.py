"""Exercise real firmware wheel control with host GPIO/timer/I2C stubs."""
import os
from pathlib import Path
import subprocess
import tempfile

from build_native_core import find_compiler

ROOT = Path(__file__).resolve().parents[1]


def main():
    compiler = find_compiler()
    env = os.environ.copy()
    env["PATH"] = str(Path(compiler).parent) + os.pathsep + env["PATH"]
    with tempfile.TemporaryDirectory(prefix="manual_control_test_") as directory:
        folder = Path(directory)
        (folder / "driver").mkdir()
        (folder / "freertos").mkdir()
        (folder / "Arduino.h").write_text(r'''#pragma once
#include <cstdint>
#include <cstddef>
using UBaseType_t = unsigned;
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define portENTER_CRITICAL_ISR(x) ((void)(x))
#define portEXIT_CRITICAL_ISR(x) ((void)(x))
#define IRAM_ATTR
#define OUTPUT 1
#define HIGH 1
#define LOW 0
inline void pinMode(int,int) {}
inline void digitalWrite(int,int) {}
struct hw_timer_t {};
inline hw_timer_t timer;
inline hw_timer_t* timerBegin(int,int,bool) { return &timer; }
inline void timerAttachInterrupt(hw_timer_t*,void(*)(),bool) {}
inline void timerAlarmWrite(hw_timer_t*,uint64_t,bool) {}
inline void timerAlarmEnable(hw_timer_t*) {}
struct Stream { void print(const char*){} void println(){} void println(const char*){}
    template<class... A> void printf(const char*,A...){} };
inline Stream Serial;
''')
        (folder / "freertos/semphr.h").write_text(r'''#pragma once
#include <cstdint>
using SemaphoreHandle_t = void*;
inline int semaphore_takes=0;
constexpr int pdTRUE=1;
constexpr uint32_t portMAX_DELAY=0xffffffff;
inline SemaphoreHandle_t xSemaphoreCreateMutex(){return reinterpret_cast<void*>(1);}
inline int xSemaphoreTake(SemaphoreHandle_t,uint32_t){++semaphore_takes;return pdTRUE;}
inline void xSemaphoreGive(SemaphoreHandle_t){}
''')
        (folder / "freertos/queue.h").write_text(r'''#pragma once
#include "semphr.h"
#include <cassert>
#include <deque>
#include <vector>
#include <cstring>
struct Queue { size_t capacity,size; std::deque<std::vector<char>> rows; };
using QueueHandle_t=Queue*;
inline QueueHandle_t xQueueCreate(size_t n,size_t size){return new Queue{n,size,{}};}
inline int xQueueSend(QueueHandle_t q,const void* p,uint32_t wait){
    assert(wait==0);if(q->rows.size()==q->capacity)return 0;
    const auto* b=static_cast<const char*>(p);q->rows.emplace_back(b,b+q->size);return pdTRUE;
}
inline int xQueueReceive(QueueHandle_t q,void* p,uint32_t wait){
    assert(wait==0);if(q->rows.empty())return 0;
    std::memcpy(p,q->rows.front().data(),q->size);q->rows.pop_front();return pdTRUE;
}
''')
        (folder / "driver/gpio.h").write_text(
            '#pragma once\nusing gpio_num_t = int;\ninline void gpio_set_level(int,int) {}\n')
        (folder / "Wire.h").write_text(r'''#pragma once
#include "Arduino.h"
struct BusState { int error=0; uint16_t angle=0; };
inline BusState buses[2];
class TwoWire {
    int id; uint8_t reg=0; size_t pos=0;
public:
    explicit TwoWire(int n):id(n){}
    bool begin(int,int,uint32_t){return true;}
    void setTimeOut(uint16_t){}
    void beginTransmission(uint8_t){}
    size_t write(uint8_t n){reg=n;return 1;}
    uint8_t endTransmission(bool){return buses[id].error;}
    size_t requestFrom(uint8_t,size_t n,bool){pos=0;return n;}
    int read(){if(reg==0x0B)return 0x20;return pos++==0?buses[id].angle>>8:buses[id].angle&255;}
};
''')
        (folder / "test.cpp").write_text(r'''#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>
#include "wheel_control.hpp"
#include "telemetry.hpp"
int main(){
    struct Sink:firmware::ITelemetrySink {
        std::string output;
        void write(const char* text) override {output+=text;}
        const char* name() const override {return "test";}
    } sink,mirror;
    firmware::TelemetryPublisher publisher(&sink,&mirror);
    publisher.publishEvent("NAV","start accepted");
    for(int i=0;i<30;++i)publisher.enqueueMessage("queued\n");
    assert(sink.output.empty() && mirror.output.empty() && semaphore_takes==0);
    publisher.serviceMessages();
    assert(sink.output==mirror.output);
    assert(sink.output.find("[EVENT][NAV] start accepted\n")==0);
    const auto drained=sink.output;
    publisher.serviceMessages();
    assert(sink.output==drained);
    nav::NavigationConfig c;
    c.wheel_closed_loop_enabled=true;
    c.stepper_left.max_step_accel_hz_per_s=5000;
    c.stepper_right.max_step_accel_hz_per_s=5000;
    c.stepper_left.wheel_radius_m=c.stepper_right.wheel_radius_m=.0635f;
    firmware::StepperMotorDriver motor;
    assert(motor.begin(c.stepper_left,c.stepper_right,c.drive.wheel_base_m,c.drive.max_wheel_speed_mps));
    firmware::WheelControlSystem wheels;
    assert(wheels.begin(c,&motor));
    uint64_t now=1000000;
    double left_counts=0,right_counts=0;
    float right_feedback_sign=1;
    auto tick=[&](bool stalled=false){
        if(!stalled){
            left_counts+=nav::stepRateToRpm(motor.leftAxis().currentRateHz(),c.stepper_left)*4096/60*.01;
            right_counts+=right_feedback_sign*nav::stepRateToRpm(motor.rightAxis().currentRateHz(),c.stepper_right)*4096/60*.01;
        }
        buses[0].angle=static_cast<uint16_t>(static_cast<int64_t>(std::llround(left_counts))&4095);
        buses[1].angle=static_cast<uint16_t>(static_cast<int64_t>(std::llround(right_counts))&4095);
        wheels.update(now); now+=10000;
    };
    tick();
    wheels.setNormalizedTarget(.5f/c.drive.max_wheel_speed_mps,.5f/c.drive.max_wheel_speed_mps);
    for(int i=0;i<1000;++i){
        tick();
        assert(!wheels.faultStopActive() && !wheels.emergencyStopActive());
    }
    assert(motor.leftAxis().currentRateHz()>0 && motor.rightAxis().currentRateHz()>0);
    assert(std::fabs(wheels.snapshot().left.error_rpm)<1);
    assert(std::fabs(wheels.snapshot().right.error_rpm)<1);
    wheels.stop();
    for(int i=0;i<160;++i)tick();
    assert(motor.idle());
    for(int reversal=0;reversal<12;++reversal){
        const float target=reversal%2 ? -.85f : .85f;
        wheels.setNormalizedTarget(target,target);
        for(int i=0;i<160;++i){
            tick();
            if(wheels.emergencyStopActive()){
                std::fprintf(stderr,"unexpected latch during reversal %d at cycle %d\n",reversal,i);
                return 1;
            }
        }
        assert(target*motor.leftAxis().currentRateHz()>0);
    }
    for(int packet=0;packet<40;++packet){
        const float target=packet%2 ? -.85f : .85f;
        wheels.setNormalizedTarget(target,-target);
        for(int i=0;i<10;++i){tick();assert(!wheels.emergencyStopActive());}
    }
    wheels.stop();
    for(int i=0;i<160;++i)tick();
    assert(!wheels.emergencyStopActive());
    assert(motor.idle());
    right_feedback_sign=-1;
    wheels.setNormalizedTarget(.4f,.4f);
    for(int i=0;i<200 && !wheels.faultStopActive();++i)tick();
    assert(wheels.faultStopActive());
    assert(!wheels.emergencyStopActive());
    assert(std::string(wheels.snapshot().fault_reason)=="right_tracking");
    assert(wheels.snapshot().encoder_healthy);
    assert(wheels.snapshot().deadline_misses==0);
    assert(motor.idle());
    wheels.setNormalizedTarget(.4f,.4f);
    tick();
    assert(motor.idle());
    wheels.clearFault();
    tick();
    assert(motor.idle());
    wheels.setNormalizedTarget(.4f,.4f);
    for(int i=0;i<200 && !wheels.faultStopActive();++i)tick();
    assert(wheels.faultStopActive());
    assert(!wheels.emergencyStopActive());
    assert(std::string(wheels.snapshot().fault_reason)=="right_tracking");
    wheels.clearEmergencyStop();
    tick();
    assert(wheels.faultStopActive());
    right_feedback_sign=1;
    wheels.clearFault();
    tick();
    assert(motor.idle());
    wheels.setNormalizedTarget(.4f,.4f);
    for(int i=0;i<150;++i)tick();
    assert(!wheels.faultStopActive());
    assert(motor.rightAxis().currentRateHz()>0);
    wheels.stop();
    for(int i=0;i<160;++i)tick();
    assert(motor.idle());
    wheels.setNormalizedTarget(.85f,.85f);
    for(int i=0;i<200;++i)tick(true);
    assert(wheels.faultStopActive());
    assert(!wheels.emergencyStopActive()); // genuine stall still stops
    wheels.setNormalizedTarget(-.85f,-.85f);
    tick(true);
    assert(motor.idle()); // commands cannot bypass latch
    wheels.clearFault();
    tick(true);
    assert(motor.idle()); // reset alone never resumes
    wheels.setNormalizedTarget(.4f,.4f);
    for(int i=0;i<150;++i)tick();
    assert(!wheels.faultStopActive());
    assert(motor.leftAxis().currentRateHz()>0);
    wheels.emergencyStop();
    wheels.clearFault();
    tick();
    assert(wheels.emergencyStopActive());
    assert(motor.idle());
    wheels.clearEmergencyStop(); // even without an intervening wheel task cycle
    tick();
    assert(motor.idle());
    wheels.setNormalizedTarget(.4f,.4f);
    for(int i=0;i<150;++i)tick();
    buses[1].error=2;
    tick();
    assert(wheels.faultStopActive());
    assert(!wheels.emergencyStopActive());
    assert(motor.idle());
    assert(std::string(wheels.snapshot().fault_reason)=="encoder_feedback");
    buses[1].error=0;
    now+=60000; // ambiguous encoder gap deliberately requires explicit zero
    tick();
    wheels.clearFault();
    wheels.setNormalizedTarget(.4f,.4f);
    tick();
    assert(wheels.faultStopActive());
    assert(!wheels.emergencyStopActive()); // reset alone cannot cure lost baseline
    wheels.setNormalizedTarget(.4f,.4f); // rejected while latched
    assert(wheels.requestOdometryReset(wheels.snapshot().odometry.pose,true));
    tick();
    assert(wheels.snapshot().encoder_healthy);
    assert(motor.idle());
    assert(wheels.faultStopActive());
    assert(!wheels.emergencyStopActive()); // encoder zero does not acknowledge the fault
    wheels.clearFault();
    tick();
    assert(motor.idle());
    wheels.setNormalizedTarget(.4f,.4f);
    for(int i=0;i<150;++i)tick();
    assert(!wheels.faultStopActive());
    assert(motor.leftAxis().currentRateHz()>0);
    wheels.stop();
    for(int i=0;i<160;++i)tick();
    firmware::DashboardCommand command;
    now+=60000;
    tick();
    assert(!wheels.snapshot().encoder_healthy);
    const auto reset_count=wheels.snapshot().pose_reset_count;
    auto initial_pose=wheels.snapshot().odometry.pose;
    initial_pose.x_m=.9f; initial_pose.y_m=1.2f; initial_pose.heading_rad=0;
    assert(wheels.requestOdometryReset(initial_pose,false)); // PREPARE uses set_pose, not encoder.zero
    tick();
    assert(wheels.snapshot().encoder_healthy);
    assert(wheels.snapshot().odometry.valid);
    assert(wheels.snapshot().pose_reset_count==reset_count+1);
    assert(std::fabs(wheels.snapshot().odometry.pose.x_m-.9f)<.001f);
    assert(motor.idle());
    buses[1].error=2;
    tick();
    assert(wheels.requestOdometryReset(initial_pose,false));
    tick();
    assert(!wheels.snapshot().encoder_healthy); // a reset cannot conceal a failed read
    buses[1].error=0;
    tick();
    assert(wheels.snapshot().encoder_healthy);
    command.kind=firmware::DashboardCommandKind::CALIBRATION_ARM;
    assert(wheels.calibrationCommand(command,now/1000));
    command.kind=firmware::DashboardCommandKind::CALIBRATION_MOVE;
    command.calibration_left_m=command.calibration_right_m=.03;
    command.calibration_speed_mps=.02;
    assert(wheels.calibrationCommand(command,now/1000));
    command.kind=firmware::DashboardCommandKind::CALIBRATION_HEARTBEAT;
    for(int i=0;i<350;++i){
        assert(wheels.calibrationCommand(command,now/1000));
        tick();
        assert(!wheels.emergencyStopActive());
    }
    assert(wheels.snapshot().calibration.state==nav::CalibrationState::COMPLETE);
    assert(motor.idle());
    wheels.setNormalizedTarget(.4f,.4f);
    for(int i=0;i<100;++i)tick();
    now+=31000; // 41 ms gap: deadline missed, but below encoder ambiguity limit.
    tick();
    assert(wheels.faultStopActive());
    assert(!wheels.emergencyStopActive());
    assert(std::string(wheels.snapshot().fault_reason)=="wheel_deadline");
    assert(motor.idle());
    wheels.clearFault();
    tick();
    assert(!wheels.faultStopActive());
    for(int i=0;i<100;++i)tick();
    command.kind=firmware::DashboardCommandKind::CALIBRATION_ARM;
    assert(wheels.calibrationCommand(command,now/1000));
    command.kind=firmware::DashboardCommandKind::CALIBRATION_MOVE;
    assert(wheels.calibrationCommand(command,now/1000));
    command.kind=firmware::DashboardCommandKind::CALIBRATION_HEARTBEAT;
    right_feedback_sign=-1;
    for(int i=0;i<300 && !wheels.faultStopActive();++i){
        assert(wheels.calibrationCommand(command,now/1000));
        tick();
    }
    assert(wheels.faultStopActive());
    assert(!wheels.emergencyStopActive());
    assert(std::string(wheels.snapshot().fault_reason)=="calibration_fault");
    assert(motor.idle());
}
''')
        executable = folder / ("test.exe" if os.name == "nt" else "test")
        sources = [ROOT / "firmware/src" / name for name in
                   ("wheel_control.cpp", "as5600_encoder.cpp", "stepper_driver.cpp", "telemetry.cpp", "serial_output.cpp")]
        sources += list((ROOT / "navigation_core/src").glob("*.cpp"))
        subprocess.run([
            compiler, "-std=c++17", "-DNAVIGATION_IGNORE_LOCAL_SECRETS=1",
            "-DNAV_LOG_LEVEL=0", "-I" + str(folder),
            "-I" + str(ROOT / "firmware/include"),
            "-I" + str(ROOT / "navigation_core/include"),
            str(folder / "test.cpp"), *map(str, sources), "-o", str(executable),
        ], check=True, env=env)
        subprocess.run([str(executable)], check=True, env=env)
    print("Manual control checks passed: 10 s at 0.5 m/s, 12 reversals, 40 rapid packets, right tracking latch/recovery, stop, stall, latch, reset, encoder recovery, calibration")


if __name__ == "__main__":
    main()
