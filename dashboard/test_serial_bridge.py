import unittest
from unittest.mock import Mock, patch
from dashboard.serial_bridge import SerialBridge

class SerialOpenTests(unittest.TestCase):
    def test_reconnect_does_not_toggle_reset_lines_on_open(self):
        port = Mock(is_open=True)
        def opened():
            self.assertFalse(port.dtr)
            self.assertFalse(port.rts)
            self.assertEqual(port.port, "COM9")
        port.open.side_effect = opened
        with patch("dashboard.serial_bridge.serial.Serial", return_value=port) as factory, patch("dashboard.serial_bridge.threading.Thread"):
            bridge = SerialBridge(Mock(), Mock())
            bridge.connect("COM9", 115200)
            self.assertIsNone(factory.call_args.kwargs["port"])
            port.open.assert_called_once()
            bridge.disconnect()
