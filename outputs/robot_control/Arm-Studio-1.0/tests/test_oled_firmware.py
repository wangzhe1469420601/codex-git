"""Firmware compatibility during the OLED update; no serial device access."""
import unittest
from backend.transport import FirmwareClient, DeviceError
from tests.test_transport import FakeLink


class OledFirmwareTests(unittest.TestCase):
    def client_for(self, build):
        link = FakeLink()
        def replace_build(request, reply):
            if request['T'] == 510:
                reply['build'] = build
        link.rewrite = replace_build
        return FirmwareClient(link)

    def test_oled_firmware_handshake_and_feedback(self):
        client = self.client_for('roarm-servo-console-0.3.3')
        self.assertEqual(client.handshake()['build'], 'roarm-servo-console-0.3.3')
        self.assertEqual(client.refresh()['firmware'], 'roarm-servo-console-0.3.3')

    def test_prior_firmware_works_until_board_is_updated(self):
        client = self.client_for('roarm-servo-console-0.3.2')
        client.handshake()
        self.assertEqual(client.refresh()['firmware'], 'roarm-servo-console-0.3.2')

    def test_unknown_firmware_is_rejected(self):
        with self.assertRaisesRegex(DeviceError, 'Unsupported firmware'):
            self.client_for('roarm-servo-console-0.3.5').handshake()


if __name__ == '__main__':
    unittest.main()
