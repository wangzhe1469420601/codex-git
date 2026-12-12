"""The dev13 client has one current HOME operation and no legacy fallback."""
import importlib.util
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from arm_absolute_client import protocol as p
from control.service import UnifiedControlService,FIRMWARE
import feedback_control as cli


class Dev13EntrypointTests(unittest.TestCase):
    def test_legacy_service_and_module_are_removed(self):
        self.assertFalse(hasattr(UnifiedControlService,"home"))
        self.assertIsNone(importlib.util.find_spec("arm_absolute_client.home"))

    def test_protocol_rejects_legacy_home_before_wire(self):
        self.assertNotIn("home",p.SESSION_OPERATIONS)
        with self.assertRaises(p.ProtocolError): p.encode_command(1,"home",{})

    def test_dev13_current_home_and_historical_identity_are_preserved(self):
        self.assertEqual(FIRMWARE,"2.0.0-rc.9-dev.14")
        self.assertEqual(p.HOME,(2040,2040,2049,2140,2567,2514))
        self.assertEqual(cli.LEGACY_HOME["targets_ticks"],[2044,2009,2087,2080,2562,2522])
        args=cli.parser().parse_args(["--home-feedback","--home-hash",p.HOME_HASH])
        self.assertEqual(cli.make_plan(args)["command"]["op"],"home_feedback")

    def test_cli_uses_the_production_service_and_transport(self):
        from arm_absolute_client import transport
        self.assertIs(cli.UnifiedControlService, UnifiedControlService)
        self.assertIs(transport.encode_command, p.encode_command)
        self.assertIs(transport.decode_visual_reply, p.decode_visual_reply)


if __name__=="__main__":unittest.main(verbosity=2)
