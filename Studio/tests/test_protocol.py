import pytest

from robot_studio.communication.protocol import (
    DeviceError, ProtocolError, detect_command, parse_detection,
    hello_command, parse_ready,
)


def test_valid_detection():
    result = parse_detection("STUDIO,3,42,OK,3,5,3,2,1044,1,2,0", 42)
    assert (result.node, result.configured_node, result.statusword) == (3, 3, 0x0414)
    assert detect_command(42) == "DETECT,42"


@pytest.mark.parametrize("line", [
    "STUDIO,9,42,OK,3,5,3,2,1044,1,2,0",
    "STUDIO,3,43,OK,3,5,3,2,1044,1,2,0",
    "STUDIO,3,42,OK,3,5,1,2,1044,1,2,0",
    "STUDIO,3,42,OK,0,5,0,2,1044,1,2,0",
    "STUDIO,3,42,OK,127,5,127,2,1044,1,2,0",
    "STUDIO,3,42,OK,3,0,3,2,1044,1,2,0",
    "STUDIO,3,42,OK,3,5,3,65536,1044,1,2,0",
    "STUDIO,3,42,OK,3,5,3,2,1044",
    "STUDIO,3,42,OK,3,5,3,2,1044,1,0",
])
def test_invalid_detection(line):
    with pytest.raises(ProtocolError):
        parse_detection(line, 42)


def test_device_error():
    with pytest.raises(DeviceError, match="SDO_TIMEOUT"):
        parse_detection("STUDIO,3,42,ERR,SDO_TIMEOUT", 42)


def test_handshake():
    assert hello_command(42) == "HELLO,42"
    parse_ready("STUDIO,3,42,READY", 42)


@pytest.mark.parametrize("line", ["STUDIO,1,42,READY", "STUDIO,3,43,READY",
                                  "STUDIO,3,42,OK", "STUDIO,3,42,READY,0"])
def test_invalid_handshake(line):
    with pytest.raises(ProtocolError):
        parse_ready(line, 42)


def test_stale_ready_id():
    from robot_studio.communication.protocol import ready_request_id
    assert ready_request_id("STUDIO,3,987385011,READY") == 987385011


@pytest.mark.parametrize("line", ["STUDIO,3,0,READY", "STUDIO,3,42,OK",
                                  "STUDIO,1,42,READY", "STUDIO,3,42,READY,0"])
def test_invalid_stale_ready(line):
    from robot_studio.communication.protocol import ready_request_id
    with pytest.raises(ProtocolError):
        ready_request_id(line)


def test_recovery_protocol():
    from robot_studio.communication.protocol import recover_command, parse_recovery
    assert recover_command(42) == "CAN_RECOVER,42"
    parse_recovery("STUDIO,3,42,RECOVERED", 42)
    with pytest.raises(DeviceError, match="CAN_RECOVERY_TIMEOUT"):
        parse_recovery("STUDIO,3,42,ERR,CAN_RECOVERY_TIMEOUT", 42)
    with pytest.raises(ProtocolError):
        parse_recovery("STUDIO,3,43,RECOVERED", 42)
    with pytest.raises(ProtocolError):
        parse_recovery("STUDIO,3,42,READY", 42)


def test_node_configuration_protocol():
    from robot_studio.communication.protocol import (apply_node_command, save_node_command,
        parse_applied, parse_saved)
    assert apply_node_command(42, 1, 3) == "APPLY_NODE,42,1,3"
    assert save_node_command(42, 3) == "SAVE_NODE,42,3"
    assert parse_applied("STUDIO,3,42,OK,1,5,3,2,1044,1,0,1", 42, 3).node == 1
    assert parse_saved("STUDIO,3,42,OK,3,5,3,2,1044,1,2,2", 42, 3).phase == 2
    assert parse_detection("STUDIO,3,42,OK,3,5,3,2,1044,1,2,3", 42).node == 3
    with pytest.raises(ProtocolError):
        apply_node_command(42, 1, 127)
    with pytest.raises(ProtocolError):
        parse_saved("STUDIO,3,42,OK,3,5,3,2,1044,1,0,2", 42, 3)
    with pytest.raises(ProtocolError):
        parse_applied("STUDIO,3,42,OK,1,5,3,2,1044,1,0,1", 42, 4)


def test_initialization_response():
    from robot_studio.communication.protocol import MotorSettings, initialize_command, parse_initialized
    settings = MotorSettings()
    line = ("STUDIO,3,42,INITIALIZED,1,5,1,0,1044,0,0,0,0,0,1844572,"
            "0,8,1000,8325072,3503,11259,100,1000,1")
    assert initialize_command(42, 1, settings) == "MOTOR_INIT,42,1,1000,2000,3503,100,1000"
    assert initialize_command(42, 3, settings, True) == "MOTOR_INIT,42,3,1000,2000,3503,100,1000,1"
    with pytest.raises(ProtocolError):
        initialize_command(42, 3, settings, 1)
    r = parse_initialized(line, 42, 1, settings)
    assert (r.node, r.cw, r.producer, r.disable_writes) == (1, 0, 1000, 1)
    with pytest.raises(ProtocolError):
        parse_initialized(line, 43, 1, settings)
    with pytest.raises(ProtocolError):
        parse_initialized(line, 42, 2, settings)
    with pytest.raises(ProtocolError):
        parse_initialized(line.replace(",0,1044,", ",15,1044,"), 42, 1, settings)
    with pytest.raises(ProtocolError):
        parse_initialized(line + ",0", 42, 1, settings)
    with pytest.raises(ProtocolError):
        parse_initialized(line, 42, 1, MotorSettings(profile_acceleration=100))
    with pytest.raises(ProtocolError):
        initialize_command(42, 1, MotorSettings(producer=500))


def test_mode_protocol():
    from robot_studio.communication.protocol import mode_command, parse_mode_state, SettlingSettings
    assert mode_command(42, "PREPARE", 1, SettlingSettings()) == "MODE_PREPARE,42,1,1200,3,20"
    assert mode_command(42, "PREPARE", 1, SettlingSettings(2400,7,20)) == "MODE_PREPARE,42,1,2400,7,20"
    with pytest.raises(ProtocolError):
        mode_command(42, "PREPARE", 1)
    assert mode_command(42, "STOP") == "MODE_STOP,42"
    r = parse_mode_state("STUDIO,3,42,MODE_STATE,3,1,2,10,1975275,0,55,NONE", 42)
    assert (r.state, r.step, r.total) == (3,2,10)
    with pytest.raises(ProtocolError):
        parse_mode_state("STUDIO,3,43,MODE_STATE,3,1,2,10,1975275,0,55,NONE", 42)
    with pytest.raises(ProtocolError):
        mode_command(42, "PREPARE", 2)


def test_mode3_settling_settings():
    from robot_studio.communication.protocol import SettlingSettings, mode_command
    assert mode_command(42, "PREPARE", 3, SettlingSettings()) == "MODE_PREPARE,42,3,1200,3,20"
    assert mode_command(42, "PREPARE", 3, SettlingSettings(2400, 5, 30)) == "MODE_PREPARE,42,3,2400,5,30"
    for invalid in (SettlingSettings(1199,3,20), SettlingSettings(1200,2,20),
                    SettlingSettings(1200,3,19), SettlingSettings(2401,3,20)):
        with pytest.raises(ProtocolError):
            mode_command(42, "PREPARE", 3, invalid)
    with pytest.raises(ProtocolError):
        mode_command(42, "PREPARE", 3)


def test_mode7_prepare_command():
    from robot_studio.communication.protocol import mode_command, parse_mode_state
    assert mode_command(42, "PREPARE", 7) == "MODE_PREPARE,42,7"
    r = parse_mode_state("STUDIO,3,42,MODE_STATE,2,7,0,4800,2044699,0,1076,NONE", 42)
    assert (r.state,r.mode,r.total) == (2,7,4800)
    r = parse_mode_state("STUDIO,3,42,MODE_STATE,5,7,4800,4800,2044699,0,1076,NONE",42)
    assert r.step == 4800
    with pytest.raises(ProtocolError):
        parse_mode_state("STUDIO,3,42,MODE_STATE,3,7,0,16,2044699,0,1076,NONE",42)
    for step, total in ((0,4500), (4801,4800), (4800,4801), (11,10)):
        with pytest.raises(ProtocolError):
            parse_mode_state(f"STUDIO,3,42,MODE_STATE,3,7,{step},{total},2044699,0,1076,NONE",42)

def test_fault_disable_protocol():
    from robot_studio.communication.protocol import fault_disable_command, parse_fault_disabled
    assert fault_disable_command(42, 126) == "FAULT_DISABLE,42,126"
    parse_fault_disabled("STUDIO,3,42,FAULT_DISABLED", 42)
    with pytest.raises(ProtocolError):
        fault_disable_command(42, 127)
    with pytest.raises(ProtocolError):
        parse_fault_disabled("STUDIO,3,43,FAULT_DISABLED", 42)
    with pytest.raises(DeviceError):
        parse_fault_disabled("STUDIO,3,42,ERR,FAULT_DISABLE_ENTRY", 42)

def test_24v_initialization_profile():
    from robot_studio.communication.protocol import MotorSettings, initialize_command, parse_initialized
    from robot_studio.communication.supply_profile import supply_matches
    settings = MotorSettings(nominal_voltage=24)
    line = ("STUDIO,3,42,INITIALIZED,4,5,1,0,1044,0,0,0,0,0,1844572,"
            "0,8,1000,8325072,3503,7848,100,1000,1")
    assert initialize_command(42, 4, settings) == "MOTOR_INIT,42,4,1000,2000,3503,100,1000,0,24"
    assert initialize_command(42, 4, settings, True).endswith(",1,24")
    assert parse_initialized(line, 42, 4, settings).voltage == 7848
    with pytest.raises(ProtocolError):
        parse_initialized(line, 42, 4, MotorSettings())
    with pytest.raises(ProtocolError):
        parse_initialized(line.replace(",7848,", ",11259,"), 42, 4, settings)
    with pytest.raises(ProtocolError):
        initialize_command(42, 4, MotorSettings(nominal_voltage=48))
    assert supply_matches(24, 24 * 327) and not supply_matches(36, 24 * 327)
