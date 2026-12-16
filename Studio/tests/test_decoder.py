from robot_studio.communication.protocol import Detection
from robot_studio.modules.motor_testing.decoder import detection_meanings


def test_manual_bit_definitions():
    # Pure value decoding, no emulated device or transport.
    meanings = detection_meanings(Detection(1, 5, 1, 2, 0x0414, 1))
    assert "Bit 1: Voltage output" in meanings["controlword"]
    assert "Bit 2: Allows operate" in meanings["statusword"]
    assert "Bit 4: Voltage output" in meanings["statusword"]
    assert "Bit 10: Target position reached indication" in meanings["statusword"]
    assert meanings["mode"] == "Position mode"


def test_undefined_bits_and_mode():
    meanings = detection_meanings(Detection(1, 4, 1, 0x8000, 0x0080, 99))
    assert "Undefined bits set: 15" in meanings["controlword"]
    assert "Undefined bits set: 7" in meanings["statusword"]
    assert meanings["mode"] == "Not defined in manual"
