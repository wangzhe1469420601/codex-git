from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def test_oled_uses_short_dev54_label_without_changing_protocol_identity():
    source = (ROOT / "firmware/src/main.cpp").read_text(encoding="utf-8")
    controller = (ROOT / "firmware/include/controller.hpp").read_text(encoding="utf-8")
    assert 'VersionDisplay("dev54",millis())' in source
    assert 'VERSION = "2.0.0-rc.9-arm2"' not in controller
    assert 'VERSION = "2.0.0-rc.9-dev.54-arm2"' in controller
