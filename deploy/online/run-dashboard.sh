#!/bin/sh
set -eu
cd /home/wideband/trolley-navigation
set -a
. /home/wideband/.config/uwb/mqtt.env
TROLLEY_MQTT_HOST=103-155-224-184.sslip.io
TROLLEY_MQTT_PORT=8883
TROLLEY_MQTT_TLS=1
TROLLEY_DEFAULT_MODE=hardware
TROLLEY_REMOTE_DASHBOARD=1
TROLLEY_MQTT_USERNAME="$MQTT_USER"
TROLLEY_MQTT_PASSWORD="$MQTT_PASS"
PYTHONPATH=/home/wideband/trolley-navigation/deps:/home/wideband/trolley-navigation
SDL_VIDEODRIVER=dummy
export TROLLEY_MQTT_HOST TROLLEY_MQTT_PORT TROLLEY_MQTT_TLS TROLLEY_DEFAULT_MODE TROLLEY_REMOTE_DASHBOARD
export TROLLEY_MQTT_USERNAME TROLLEY_MQTT_PASSWORD PYTHONPATH SDL_VIDEODRIVER
exec /usr/bin/python3 -m uvicorn dashboard.main:app --host 127.0.0.1 --port 8003
