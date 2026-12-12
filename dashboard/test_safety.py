import copy
import json
import unittest
from unittest.mock import Mock, patch

from fastapi import HTTPException
from dashboard import main
from dashboard.serial_bridge import SerialBridge
from dashboard.mqtt_bridge import MqttBridge


class TransportSafetyTests(unittest.TestCase):
    def setUp(self):
        self.packets, self.events = [], []
        self.bridge = SerialBridge(self.packets.append, lambda *event: self.events.append(event))

    def test_serial_reassembles_timeout_fragments_and_crlf(self):
        self.bridge._receive_bytes(b'{"type":"tele')
        self.assertFalse(self.packets)
        self.bridge._receive_bytes(b'metry","timestamp_ms":1}\r\n')
        self.assertEqual(self.packets, [{"type": "telemetry", "timestamp_ms": 1}])

    def test_connect_sets_reset_lines_before_open(self):
        device = Mock(is_open=True)
        def opened():
            self.assertIs(device.dtr, False)
            self.assertIs(device.rts, False)
            self.assertEqual(device.port, 'COM9')
        device.open.side_effect = opened
        with patch('dashboard.serial_bridge.serial.Serial', return_value=device) as constructor, \
             patch('dashboard.serial_bridge.threading.Thread'):
            self.bridge.connect('COM9', 115200)
            constructor.assert_called_once_with(port=None, baudrate=115200, timeout=.02, write_timeout=.5)
            device.open.assert_called_once()
            self.assertTrue(self.bridge.connected)
            self.bridge.disconnect()

    def test_oversized_line_discards_valid_looking_tail(self):
        self.bridge._receive_bytes(b'x' * 8193 + b'{"type":"telemetry"}\n')
        self.assertFalse(self.packets)
        self.bridge._receive_bytes(b'{"type":"telemetry"}\n')
        self.assertEqual(len(self.packets), 1)

    def test_nonfinite_telemetry_never_reaches_station(self):
        for value in (b'NaN', b'Infinity', b'1e999'):
            self.bridge._receive_bytes(b'{"type":"telemetry","x":' + value + b'}\n')
        self.assertFalse(self.packets)
        self.assertIsNone(self.bridge.last_rx_monotonic)
        self.bridge._receive_bytes(b'{"type":"ack"}\n')
        self.assertIsNone(self.bridge.last_rx_monotonic)

    def test_stop_flushes_pending_motion(self):
        self.bridge._port = Mock(is_open=True)
        self.bridge.send({"type": "motor.manual", "linear_mps": 0.2})
        self.bridge.send({"type": "estop"})
        self.assertEqual(self.bridge._outgoing.qsize(), 1)
        self.assertEqual(self.bridge._outgoing.get_nowait()[1], "estop")

    def test_mqtt_ack_and_retained_telemetry_do_not_arm(self):
        bridge = MqttBridge(self.packets.append, lambda *event: self.events.append(event))
        bridge._broker_connected = bridge._device_online = True
        for suffix, retain in (("response", False), ("telemetry", True)):
            packet = Mock(topic=bridge.topic_root + "/" + suffix,
                          payload=json.dumps({"type": suffix}).encode(), retain=retain)
            bridge._on_message(None, None, packet)
            self.assertFalse(bridge.connected)


class ApiSafetyTests(unittest.TestCase):
    def setUp(self):
        self.station = main.Station()
        self.station.mode = "hardware"
        self.replacement = patch.object(main, "station", self.station)
        self.replacement.start()

    def tearDown(self):
        self.replacement.stop()

    def test_remote_dashboard_does_not_expose_server_serial_ports(self):
        with patch.object(main, "REMOTE_DASHBOARD", True), \
             patch.object(main, "available_ports") as available, \
             patch.object(self.station.serial_bridge, "connect") as connect:
            self.assertEqual(main.ports(), [])
            available.assert_not_called()
            with self.assertRaises(HTTPException) as error:
                main.connect({"transport": "serial", "port": "COM9", "baud_rate": 115200})
            self.assertEqual(error.exception.status_code, 409)
            connect.assert_not_called()

    def test_automatic_motor_fault_releases_mission_without_operator_estop(self):
        self.station.mission_active = True
        self.station.telemetry['navigation'] = {'state': 'IDLE'}
        with patch.object(self.station, '_append_telemetry'):
            self.station.receive_packet({'type': 'wheel_telemetry', 'fault_stop': True, 'fault_reason': 'right_tracking'})
        self.assertFalse(self.station.mission_active)
        self.assertEqual(self.station.telemetry['navigation']['state'], 'IDLE')
        self.assertTrue(self.station.telemetry['fault_stop'])

    def test_invalid_controls_are_422_not_internal_errors(self):
        cases = [
            {"type": "motor.manual"}, {"type": "odometry.set_pose"},
            {"type": "navigation.destination", "node_id": None},
            {"type": "navigation.destination", "node_id": 1.5},
            {"type": "navigation.destination", "node_id": True},
            {"type": "odometry.set_pose", "x_m": float("nan"), "y_m": 0, "heading_rad": 0},
        ]
        with patch.object(self.station.mqtt_bridge, "send") as send:
            for payload in cases:
                with self.subTest(payload=payload), self.assertRaises(HTTPException) as error:
                    main.control(payload)
                self.assertEqual(error.exception.status_code, 422)
            send.assert_not_called()

    def test_simulation_cannot_send_motion_to_connected_device(self):
        self.station.mode = "simulation"
        with patch.object(self.station.mqtt_bridge, "send") as send:
            with self.assertRaises(HTTPException) as error:
                main.control({"type": "motor.manual", "linear_mps": 0.2, "angular_radps": 0})
            self.assertEqual(error.exception.status_code, 409)
            send.assert_not_called()

    def test_rejected_map_cannot_mutate_live_map_or_scene(self):
        before_map, before_scene = copy.deepcopy(self.station.map), copy.deepcopy(self.station.scene)
        candidate = {**before_map, "width_m": 0.01}
        with patch.object(main, "atomic_json_write") as write:
            with self.assertRaises(HTTPException):
                main.update_map(candidate)
            write.assert_not_called()
        self.assertEqual(self.station.map, before_map)
        self.assertEqual(self.station.scene, before_scene)

    def test_bad_packet_cannot_poison_snapshots(self):
        before = copy.deepcopy(self.station.telemetry)
        for packet in ({"type": "telemetry", "x": float("nan")},
                       {"type": "telemetry", "navigation": None}):
            self.station.receive_packet(packet)
            self.assertEqual(self.station.telemetry, before)
        snapshot = self.station.snapshot()
        snapshot["telemetry"]["source"] = "changed"
        self.assertEqual(self.station.telemetry, before)
        json.dumps(self.station.snapshot(), allow_nan=False)

    def test_other_packets_cannot_refresh_old_encoder_data(self):
        with patch.object(self.station, "_append_telemetry"):
            self.station.receive_packet({"type": "wheel_telemetry", "encoder_healthy": True,
                "left": {"actual_rpm": 20}, "odometry_pose": {"valid": True}})
            self.station.packet_received_at["wheel_telemetry"] -= 3
            self.station.receive_packet({"type": "telemetry"})
        telemetry = self.station.snapshot()["telemetry"]
        self.assertFalse(telemetry["encoder_healthy"])
        self.assertFalse(telemetry["odometry_pose"]["valid"])
        self.assertNotIn("left", telemetry)

    def test_mock_generator_uses_device_uptime(self):
        from scripts.generate_mock_position import read_device_clock
        port = Mock()
        port.readline.side_effect = [b'boot log\n', b'{"type":"telemetry","timestamp_ms":42000}\n']
        timestamp, received = read_device_clock(port)
        self.assertEqual(timestamp, 42000)
        self.assertGreater(received, 0)


if __name__ == "__main__":
    unittest.main()
