# Online control integration status (12 December 2026)

## What is available locally

- The existing laptop dashboard retains USB Serial and local Wi-Fi/MQTT modes.
- `TROLLEY_MQTT_HOST`, `TROLLEY_MQTT_PORT`, `TROLLEY_MQTT_USERNAME`,
  `TROLLEY_MQTT_PASSWORD`, and `TROLLEY_MQTT_TLS=1` can point the dashboard at
  an external broker. In this mode the dashboard does not start its own broker.
- On a firmware build with MQTT telemetry enabled, an ESP32 without Wi-Fi
  credentials creates a temporary `SmartTrolley-XXXX` access point. Its random
  password is printed to USB Serial. Connect a phone or laptop to that AP, open
  `http://192.168.4.1/`, select a 2.4 GHz network, and enter its password. The
  ESP32 saves the choice in NVS and restarts. `WIFI:RESET` on USB Serial clears
  those saved credentials and restarts the setup AP, even if a legacy fallback
  SSID was compiled into `local_secrets.hpp`.

## Connecting the ESP32

1. On the development laptop, `firmware/include/local_secrets.hpp` (ignored by
   Git) is configured for `103-155-224-184.sslip.io:8883`, MQTT TLS, and the
   broker account already used by the server. The broker password is distinct
   from the dashboard website password. Do not copy it into tracked files.
2. With the wheels safely raised, plug the ESP32 into USB and identify its COM
   port with `pio device list`. Upload from the repository root using
   `pio run -e esp32-s3-devkitc-1 -t upload --upload-port COMx` (replace `COMx`).
3. Open `pio device monitor -p COMx -b 115200`, send `WIFI:RESET` followed by
   Enter, and connect to the `SmartTrolley-XXXX` AP. This machine's ignored
   `local_secrets.hpp` sets its password to `smarttrolley`; other builds use a
   random password shown in Serial unless configured explicitly.
   Connect a phone or laptop to that AP, open `http://192.168.4.1/`, and select
   the desired 2.4 GHz Wi-Fi with internet access.
4. After restart, check Serial for Wi-Fi association and broker connection.
   Open the dashboard in Hardware mode and select Wi-Fi/MQTT. The dashboard
   should report `device_online` and fresh telemetry before any control.

Later on 12 December, COM9 was detected and the TLS firmware was uploaded with
flash hash verification. The setup AP was observed as `SmartTrolley-C398` with
the requested `smarttrolley` password. The user's current public Wi-Fi is not
suitable for a complete broker test; server telemetry still reports ESP offline.
The local USB dashboard was reconnected to COM9 after upload and reported IDLE
with both motor commands at zero. Online motion remains unverified.

## Server deployment and observation

- The dashboard is deployed in its own `/home/wideband/trolley-navigation`
  directory and `trolley-dashboard.service`, bound to `127.0.0.1:8003`.
  Caddy has a new `trolley.caddy` site at
  `https://trolley.103-155-224-184.sslip.io/` with Basic authentication.
  Existing shopping and UWB applications were left in place.
- The dashboard connects to the existing Mosquitto broker on port 8883 with
  verified TLS using the server's existing MQTT account. Broker connection is
  confirmed; no ESP32 has appeared online in the dashboard yet.
- The actual UWB position URL is
  `http://uwb.103-155-224-184.sslip.io/api/v1/navigation/position`.
  It currently returns HTTP 404 with `no tag position available`. Its map
  endpoint reports **6 × 9 m**, while the user confirmed the physical project
  map is **9 × 6 m**. UWB correction/navigation remains disconnected until
  the coordinate transform and tag mapping are established. No UWB service
  configuration or data was changed.

## Work still required for live internet control

Firmware now has a compile-time MQTT TLS option with CA and hostname
verification, but it has not been uploaded or tested on the physical ESP32.
Its saved local `local_secrets.hpp` still points at the prior broker, and must
not be overwritten without reviewing its existing hardware flags. The portal
and TLS branches are compile tested only. Online motor control remains
unverified until the ESP32 is commissioned against port 8883 and the manual
heartbeat, disconnect stop, E-stop, and recovery are observed physically.
