import json
import math

import pytest
from pydantic import ValidationError

from server.control import MAX_SPEED, MAX_YAW_RATE, STALE_MS, WATCHDOG_MS, Controller, parse_message


def message(seq=0, t=0.0, deadman=True, x=0.1, y=0.0, z=0.0, yaw=0.0, gripper="hold", **extra):
    return {"v": 1, "type": "cmd", "session": "test", "seq": seq, "t_client_ms": t, "deadman": deadman,
            "vel": {"x": x, "y": y, "z": z, "yaw": yaw}, "gripper": gripper, **extra}


def cmd(**kw):
    return parse_message(json.dumps(message(**kw)))


def driving():
    """A controller at t=20 ms with the deadman held and the arm moving."""
    c = Controller()
    c.command(cmd(seq=0, t=0, deadman=False), 0)
    c.command(cmd(seq=1, t=20), 20)
    assert c.mode == "ACTIVE" and c.tick(20)[0] == (0.1, 0, 0)
    return c


def test_moves_only_after_a_fresh_deadman_press():
    c = Controller()
    c.command(cmd(seq=0, deadman=True), 0)
    assert c.mode == "IDLE" and not any(c.tick(0)[0])


def test_deadman_release_stops_on_the_next_cycle():
    c = driving()
    c.command(cmd(seq=2, t=40, deadman=False), 40)
    assert c.tick(40) == ((0, 0, 0), 0, "hold") and c.mode == "IDLE"


def test_watchdog_stops_and_needs_release_then_press():
    c = driving()
    assert any(c.tick(20 + WATCHDOG_MS)[0])
    assert not any(c.tick(21 + WATCHDOG_MS)[0]) and c.mode == "SAFE_STOP"
    c.command(cmd(seq=2, t=300), 300)  # still holding the button when the link returns
    assert not any(c.tick(300)[0]) and c.mode == "SAFE_STOP"
    c.command(cmd(seq=3, t=320, deadman=False), 320)
    c.command(cmd(seq=4, t=340), 340)
    assert any(c.tick(340)[0])


def test_a_press_made_during_an_outage_does_not_count():
    c = Controller()
    c.command(cmd(seq=0, t=0, deadman=False), 0)
    c.tick(1000)
    c.command(cmd(seq=1, t=1000), 1000)
    assert not any(c.tick(1000)[0])


def test_reconnect_needs_a_fresh_press_and_restarts_the_sequence():
    c = driving()
    c.connect()
    assert c.command(cmd(seq=0, t=40), 40) is None
    assert not any(c.tick(40)[0])


def test_out_of_order_and_repeated_commands_are_dropped():
    c = driving()
    c.command(cmd(seq=5, t=40, x=0.2), 40)
    assert c.command(cmd(seq=4, t=30, x=-0.2), 41) == "out_of_order"
    assert c.command(cmd(seq=5, t=40, x=-0.2), 42) == "out_of_order"
    assert c.tick(42)[0] == (0.2, 0, 0)


@pytest.mark.parametrize("clock_error", [0, 5e9, -5e9])
def test_stale_commands_are_dropped_even_if_clocks_disagree(clock_error):
    c = Controller()
    c.command(cmd(seq=0, t=clock_error, deadman=False), 5)
    assert c.command(cmd(seq=1, t=clock_error + 20), 25 + STALE_MS - 1) is None
    assert c.command(cmd(seq=2, t=clock_error + 40, x=0.2), 45 + STALE_MS + 1) == "stale"
    assert c.tick(150)[0] == (0.1, 0, 0)


def test_stale_commands_do_not_feed_the_watchdog():
    c = driving()
    for i in range(20):  # a backlog that keeps arriving 150 ms late
        now = 20 + (i + 1) * 20
        c.command(cmd(seq=2 + i, t=now - 150), now)
        c.tick(now)
    assert c.mode == "SAFE_STOP"


def test_estop_latches_until_reset():
    c = driving()
    c.estop()
    for i in range(5):
        c.command(cmd(seq=2 + i, t=40 + i * 20, deadman=i % 2 == 0), 40 + i * 20)
        assert not any(c.tick(40 + i * 20)[0]) and c.mode == "ESTOP"
    c.connect()  # reconnecting must not clear it
    c.tick(5000)
    assert c.mode == "ESTOP"
    c.reset_estop()
    c.command(cmd(seq=0, t=5000), 5000)
    assert not any(c.tick(5000)[0])  # reset alone does not start motion
    c.command(cmd(seq=1, t=5020, deadman=False), 5020)
    c.command(cmd(seq=2, t=5040), 5040)
    assert any(c.tick(5040)[0])


@pytest.mark.parametrize("v", [(1, 0, 0), (0.25, 0.25, 0.25), (-9, 3, 1e300), (0.2, -0.2, 0)])
def test_speed_never_exceeds_the_cap(v):
    c = driving()
    c.command(cmd(seq=2, t=40, x=v[0], y=v[1], z=v[2], yaw=-50.0), 40)
    vel, yaw_rate, _ = c.tick(40)
    assert math.hypot(*vel) <= MAX_SPEED + 1e-9 and yaw_rate == -MAX_YAW_RATE


@pytest.mark.parametrize("bad", [
    "", "not json", "[]", "{}", json.dumps(message(v=2)), json.dumps(message(seq=-1)),
    json.dumps(message(x="0.1")), json.dumps(message(x=float("nan"))), json.dumps(message(x=float("inf"))),
    json.dumps(message(x=True)), json.dumps(message(deadman=1)), json.dumps(message(gripper="smash")),
    json.dumps(message(surprise=1)), json.dumps(message(session="s" * 65)),
    json.dumps({"v": 1, "type": "event", "name": "self_destruct", "t_ms": 0}),
])
def test_malformed_messages_are_rejected(bad):
    with pytest.raises(ValidationError):
        parse_message(bad)
