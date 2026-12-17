from __future__ import annotations

import importlib
import json
import socket
import sys
import time
from pathlib import Path
from unittest import mock

import pytest


G1_DIR = Path(__file__).resolve().parents[1] / "g1"
sys.path.insert(0, str(G1_DIR / "mocap" / "teleop"))
bridge = importlib.import_module("dex3_glove_bridge")


def glove_packet(side, thumb=0.0, index=0.0, middle=0.0, little=0.0):
    device = {"deviceType": "hand"}
    for name, value in (("Thumb", thumb), ("ForeFinger", index), ("MiddleFinger", middle), ("LittleFinger", little)):
        for bone in ("Under", "Mid", "Up"):
            device[f"{side}{name}{bone}"] = [1.0, 2.0, value]
    return {"deviceList": [device]}


def test_features_use_only_thumb_index_middle_of_selected_glove():
    packet = glove_packet("right", thumb=-10.0, index=20.0, middle=30.0, little=99.0)
    assert bridge.finger_features(packet, "right") == [30.0, 60.0, 90.0]
    assert bridge.finger_features(packet, "left") is None


def test_all_zero_glove_is_not_an_open_hand():
    device = {f"left{part}": [0.0, 0.0, 0.0] for parts in bridge.FINGER_PARTS.values() for part in parts}
    assert bridge.finger_features({"deviceList": [device]}, "left") is None


def test_closure_clamps_and_handles_inverted_span():
    assert bridge.to_closure([-5.0, 50.0, 15.0], [0.0, 0.0, 20.0], [10.0, 10.0, 10.0]) == [0.0, 1.0, 0.5]


def test_flat_calibration_is_refused():
    with pytest.raises(RuntimeError, match="thumb"):
        bridge.check_calibration([10.0, 0.0, 0.0], [11.0, 50.0, 50.0])


def test_joint_order_puts_middle_before_index():
    opened, closed = [0.0] * 7, [1.0] * 7
    assert bridge.to_targets([0.1, 0.2, 0.3], opened, closed) == [0.1, 0.1, 0.1, 0.3, 0.3, 0.2, 0.2]


def test_command_is_rate_limited_and_stays_near_measured_position():
    assert bridge.next_command([0.0], [1.0], [0.0], 0.06, 0.15) == [0.06]
    # Blocked finger: previous command is already at the error cap.
    assert bridge.next_command([0.15], [1.0], [0.0], 0.06, 0.15) == [0.15]


def test_receiver_ignores_other_senders_and_keeps_newest():
    receiver = bridge.HostReceiver("127.0.0.1", 0)
    port = receiver.sock.getsockname()[1]
    # Loopback traffic has another source address when sent from 127.0.0.2.
    other = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    other.bind(("127.0.0.2", 0))
    host = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    host.bind(("127.0.0.1", 0))
    try:
        host.sendto(json.dumps(glove_packet("left", thumb=1.0)).encode(), ("127.0.0.1", port))
        host.sendto(json.dumps(glove_packet("left", thumb=2.0)).encode(), ("127.0.0.1", port))
        other.sendto(json.dumps(glove_packet("left", thumb=3.0)).encode(), ("127.0.0.1", port))
        time.sleep(0.05)
        assert receiver.poll_features("left")[0] == 6.0
        other.sendto(json.dumps(glove_packet("left", thumb=3.0)).encode(), ("127.0.0.1", port))
        time.sleep(0.05)
        assert receiver.poll() is None
        host.sendto(b"not json", ("127.0.0.1", port))
        time.sleep(0.05)
        assert receiver.poll_features("left") is None
    finally:
        other.close()
        host.close()
        receiver.sock.close()


@pytest.fixture
def sdk_wrapper(monkeypatch):
    """The real sdk_wrapper with the Unitree SDK stubbed out."""
    pytest.importorskip("numpy")
    for name in (
        "unitree_sdk2py",
        "unitree_sdk2py.comm.motion_switcher.motion_switcher_client",
        "unitree_sdk2py.core.channel",
        "unitree_sdk2py.g1.arm.g1_arm_action_client",
        "unitree_sdk2py.g1.audio.g1_audio_client",
        "unitree_sdk2py.g1.loco.g1_loco_api",
        "unitree_sdk2py.g1.loco.g1_loco_client",
        "unitree_sdk2py.idl.default",
        "unitree_sdk2py.idl.nav_msgs.msg.dds_",
        "unitree_sdk2py.idl.sensor_msgs.msg.dds_",
        "unitree_sdk2py.idl.std_msgs.msg.dds_",
        "unitree_sdk2py.idl.unitree_go.msg.dds_",
        "unitree_sdk2py.idl.unitree_hg.msg.dds_",
        "unitree_sdk2py.rpc.client",
        "unitree_sdk2py.utils.crc",
    ):
        monkeypatch.setitem(sys.modules, name, mock.MagicMock())
    monkeypatch.syspath_prepend(str(G1_DIR / "academy"))
    monkeypatch.delitem(sys.modules, "sdk_wrapper", raising=False)
    module = importlib.import_module("sdk_wrapper")
    yield module
    sys.modules.pop("sdk_wrapper", None)


@pytest.mark.parametrize("side, topic", [("left", "rt/dex3/right/cmd"), ("right", "rt/dex3/left/cmd")])
def test_output_follows_sdk_wrapper_swap_and_keeps_targets_in_limits(sdk_wrapper, side, topic):
    output = bridge.Dex3Output(side, "lo", 0, 1.2, 0.05, 0.05)
    assert output.cmd_topic == topic
    assert output.opened == sdk_wrapper.HAND_SAFE_OPEN[side]
    assert output.closed == sdk_wrapper.HAND_CLOSED[side]
    assert bridge.to_targets([0.0] * 3, output.opened, output.closed) == output.opened
    assert bridge.to_targets([1.0] * 3, output.opened, output.closed) == output.closed
    for pose in (output.opened, output.closed):
        assert sdk_wrapper._clamp_hand(side, pose) == pose
    assert output.opened[0] == output.closed[0]
