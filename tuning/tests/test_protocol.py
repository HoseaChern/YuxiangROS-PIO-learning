import pytest

from tuning.protocol import (
    ProtocolError,
    Reply,
    Telemetry,
    encode_command,
    parse_line,
)


def test_encode_command_formats_numbers_and_names() -> None:
    assert encode_command("SET", "upright_kp", 15.0) == "@SET,upright_kp,15\n"
    assert encode_command("ARM", True) == "@ARM,1\n"
    assert encode_command("CMD", 0.06, 0.25) == "@CMD,0.06,0.25\n"
    assert encode_command("STREAM", 0) == "@STREAM,0\n"


def test_encode_command_rejects_bad_arguments() -> None:
    with pytest.raises(ProtocolError):
        encode_command("SET", "bad,name", 1.0)
    with pytest.raises(ProtocolError):
        encode_command("CMD", float("nan"), 0.0)
    with pytest.raises(ProtocolError):
        encode_command("bad name")


def test_parse_telemetry() -> None:
    message = parse_line("@T,7,12345,1,1.25,-3.50,4.00,52.5,10,-12,50.0,0.0\r\n")
    assert message == Telemetry(
        seq=7,
        timestamp_ms=12345,
        state=1,
        theta_deg=1.25,
        omega_pitch_dps=-3.5,
        omega_z_dps=4.0,
        speed_mm_s=52.5,
        pwm_left=10,
        pwm_right=-12,
        reference_speed_mm_s=50.0,
        reference_omega_z_dps=0.0,
    )
    assert message is not None and message.running


def test_parse_replies_and_ignore_logs() -> None:
    assert parse_line("[CTRL] running\n") is None
    assert parse_line("@UNKNOWN,1,2\n") is None
    assert parse_line("@OK,SET\n") == Reply("OK", ("SET",))
    reply = parse_line("@INFO,1,upright_kp,upright_kd\n")
    assert reply == Reply("INFO", ("1", "upright_kp", "upright_kd"))
    error = parse_line("@ERR,RANGE,speed_kp\n")
    assert error == Reply("ERR", ("RANGE", "speed_kp"))


def test_malformed_telemetry_raises() -> None:
    with pytest.raises(ProtocolError):
        parse_line("@T,1,2,3\n")
    with pytest.raises(ProtocolError):
        parse_line("@T,1,2,3,foo,0,0,0,0,0,0,0\n")
