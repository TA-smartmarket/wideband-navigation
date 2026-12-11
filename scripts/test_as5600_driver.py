"""Run the firmware AS5600 reader against a host Wire stub, without hardware."""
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
    with tempfile.TemporaryDirectory(prefix="as5600_test_") as directory:
        folder = Path(directory)
        (folder / "Arduino.h").write_text("#pragma once\n#include <cstdint>\n#include <cstddef>\n")
        (folder / "Wire.h").write_text(r'''#pragma once
#include "Arduino.h"
struct BusState { int error=0; uint8_t status=0x20; uint16_t angle=100; bool short_read=false; uint16_t timeout_ms=50; };
inline BusState buses[2];
class TwoWire {
    int id; uint8_t reg=0; size_t pos=0;
public:
    explicit TwoWire(int n):id(n){}
    bool begin(int,int,uint32_t){return true;}
    void setTimeOut(uint16_t ms){buses[id].timeout_ms=ms;}
    void beginTransmission(uint8_t){}
    size_t write(uint8_t n){reg=n;return 1;}
    uint8_t endTransmission(bool){return buses[id].error;}
    size_t requestFrom(uint8_t,size_t n,bool){pos=0;return buses[id].short_read?0:n;}
    int read(){if(reg==0x0B)return buses[id].status;return pos++==0?buses[id].angle>>8:buses[id].angle&255;}
};
''')
        (folder / "test.cpp").write_text(r'''#include <cassert>
#include "as5600_encoder.hpp"
int main(){
    nav::WheelEncoderConfig c;
    firmware::DualAs5600 encoders;
    assert(encoders.begin(c,c));
    assert(buses[0].timeout_ms>0 && buses[0].timeout_ms<10);
    assert(buses[1].timeout_ms>0 && buses[1].timeout_ms<10);
    assert(encoders.sample(1000000));
    assert(encoders.leftMagnetDetected() && encoders.rightMagnetDetected());
    buses[1].angle=110;
    assert(encoders.sample(1005000));
    assert(encoders.right().sample().unwrapped_counts==10);
    assert(encoders.left().sample().unwrapped_counts==0);
    assert(!encoders.sample(1005000));
    assert(encoders.left().rejectedSamples()==1);
    assert(encoders.left().communicationFailures()==0);
    assert(encoders.right().communicationFailures()==0);
    assert(encoders.sample(1010000));
    buses[1].error=2;
    assert(!encoders.sample(1020000));
    assert(!encoders.rightMagnetDetected());
    assert(encoders.rightStatus()==0);
    assert(encoders.right().communicationFailures()==1);
    buses[1].error=0;
    assert(encoders.sample(1030000));
    buses[1].short_read=true;
    assert(!encoders.sample(1040000));
    assert(!encoders.rightMagnetDetected());
    buses[1].short_read=false;
    const auto bus_failures=encoders.right().communicationFailures();
    const auto rejected=encoders.right().rejectedSamples();
    buses[1].status=0x30;
    assert(!encoders.sample(1050000));
    assert(!encoders.rightMagnetDetected());
    assert(encoders.rightStatus()==0x30);
    assert(encoders.rightAcquisition().read_ok);
    assert(!encoders.rightAcquisition().tracking_accepted);
    assert(encoders.rightAcquisition().timestamp_us==1050000);
    assert(encoders.right().communicationFailures()==bus_failures);
    assert(encoders.right().rejectedSamples()==rejected+1);
    assert(!encoders.right().healthy(1050000));

    buses[1].status=0x20;
    buses[0].angle=100; buses[1].angle=200;
    firmware::DualAs5600 diagnostics;
    assert(diagnostics.begin(c,c));
    assert(diagnostics.sample(2000000));
    buses[0].angle=2100;
    assert(!diagnostics.sample(2010000));
    assert(diagnostics.leftAcquisition().read_ok);
    assert(!diagnostics.leftAcquisition().tracking_accepted);
    assert(diagnostics.leftAcquisition().raw_angle==2100);
    assert(diagnostics.leftAcquisition().timestamp_us==2010000);
    assert(diagnostics.left().sample().raw_count==100);
    assert(diagnostics.left().sample().unwrapped_counts==0);
    assert(!diagnostics.left().healthy(2010000));
    buses[0].error=2;
    assert(!diagnostics.sample(2020000));
    assert(!diagnostics.leftAcquisition().read_ok);
    assert(diagnostics.leftAcquisition().timestamp_us==2010000);
    buses[0].error=0; buses[0].angle=500;
    assert(!diagnostics.sample(2060000));
    assert(diagnostics.leftAcquisition().read_ok);
    assert(diagnostics.leftAcquisition().raw_angle==500);
    assert(diagnostics.leftAcquisition().timestamp_us==2060000);
    assert(!diagnostics.leftAcquisition().tracking_accepted);
    assert(diagnostics.left().sample().raw_count==100);
    diagnostics.resetTrackers();
    assert(!diagnostics.leftAcquisition().read_ok);
    assert(diagnostics.sample(2070000));
    assert(diagnostics.left().sample().raw_count==500);
    assert(diagnostics.left().sample().unwrapped_counts==0);
}
''')
        executable = folder / ("test.exe" if os.name == "nt" else "test")
        subprocess.run([
            compiler, "-std=c++17", "-I" + str(folder),
            "-I" + str(ROOT / "firmware/include"),
            "-I" + str(ROOT / "navigation_core/include"),
            str(folder / "test.cpp"), str(ROOT / "firmware/src/as5600_encoder.cpp"),
            str(ROOT / "navigation_core/src/wheel_encoder.cpp"),
            str(ROOT / "navigation_core/src/geometry.cpp"), "-o", str(executable),
        ], check=True, env=env)
        subprocess.run([str(executable)], check=True, env=env)
    print("AS5600 driver checks passed: valid reads, rejected timestamps, bus errors, short reads, magnet warnings, independent acquisition versus tracking")


if __name__ == "__main__":
    main()
