import json
import time
import threading
from types import SimpleNamespace as NS

import pytest
from fastapi.testclient import TestClient

from gateway.control import control_request
from gateway.protocol import Client
from gateway.ros_adapter import Ros2Adapter
from gateway.server import create_app
from test_gateway import FakeAdapter


def frame(**fields):
    return {"v": 1, "kind": "control", "operation": "input", "axes": [0, 0, 0, 0], "buttons": [False] * 10, "shoulders": 0, **fields}


@pytest.mark.parametrize("changes", [
    {"axes": [0, 0, 0]}, {"axes": [True, 0, 0, 0]}, {"axes": [float("nan"), 0, 0, 0]},
    {"axes": [2, 0, 0, 0]}, {"buttons": [False] * 9}, {"buttons": [0] * 10},
    {"shoulders": True}, {"shoulders": 4}, {"session": "injected"}, {"topic": "/robot"},
    {"action": {}}, {"operation": "publish"},
])
def test_rejects_unbounded_or_untyped_control(changes):
    with pytest.raises(ValueError):
        control_request(frame(**changes))


def adapter_fixture(monkeypatch):
    adapter = Ros2Adapter.__new__(Ros2Adapter)
    adapter.read_only = False
    adapter.remote_path = None
    adapter.remote_active = False
    adapter.call = lambda fn: fn()
    adapter.control_owner = None
    adapter.control_session = adapter.control_environment = ""
    adapter.control_sequence = 0
    adapter.control_last = 0
    adapter.control_activated = 0
    adapter.control_received = time.monotonic()
    adapter.control_runtime = {
        "schema_version": "1", "timeout_ms": "250", "enabled": "true", "environment": "env-session",
        "session": "", "active_source": "none", "mode": "real", "state": "disarmed",
        "requested_state": "disarmed", "moving": "false", "height": ".78", "error": "",
        "action.align": "true", "action.hold": "false", "action.emergency_stop": "true",
    }
    adapter.node = NS(get_publishers_info_by_topic=lambda _: [NS()])
    packets = []
    adapter.control_publisher = NS(publish=lambda message: packets.append(json.loads(message.data)))
    monkeypatch.setitem(__import__('sys').modules, "std_msgs.msg", NS(String=lambda: NS(data="")))
    return adapter, packets


def test_exclusive_lease_guard_revalidation_sequence_and_disconnect(monkeypatch):
    adapter, packets = adapter_fixture(monkeypatch)
    owner, other = Client(), Client()
    with pytest.raises(ValueError): adapter.control(owner, {"operation": "input", **{k: v for k, v in frame().items() if k not in ('v', 'kind')}})
    pending = adapter.control(owner, {"operation": "activate"})
    assert pending["pending"] and not pending["owned"]
    assert packets[-1]["axes"] == [0, 0, 0, 0]
    session = packets[-1]["session"]
    adapter.control_runtime["session"] = session
    assert adapter.control_status(owner)["owned"]
    assert not adapter.control_status(other)["owned"]
    with pytest.raises(ValueError): adapter.control(other, {"operation": "activate"})
    with pytest.raises(ValueError): adapter.control(owner, control_request(frame(action="hold")))
    adapter.control(owner, control_request(frame(action="align")))
    assert packets[-1]["sequence"] == 2 and packets[-1]["action"] == "align"
    adapter.release_control(other)
    assert adapter.control_status(owner)["owned"]
    adapter.control_last -= 1
    assert not adapter.control_status(owner)["owned"]
    assert packets[-1]["operation"] == "release"
    with pytest.raises(ValueError): adapter.control(owner, control_request(frame()))
    adapter.control_runtime["session"] = ""
    adapter.control(owner, {"operation": "activate"})
    assert packets[-1]["session"] != session
    adapter.control_runtime["session"] = packets[-1]["session"]
    adapter.release_control(owner)
    assert adapter.control_owner is None and packets[-1]["operation"] == "release"


def test_stale_runtime_or_multiple_publishers_cannot_activate(monkeypatch):
    adapter, packets = adapter_fixture(monkeypatch)
    client = Client()
    adapter.control_received -= 1
    with pytest.raises(ValueError): adapter.control(client, {"operation": "activate"})
    adapter.control_received = time.monotonic()
    adapter.node.get_publishers_info_by_topic = lambda _: [NS(), NS()]
    with pytest.raises(ValueError): adapter.control(client, {"operation": "activate"})
    assert packets == []


def test_missing_activation_ack_releases_without_renewing_the_lease(monkeypatch):
    adapter, packets = adapter_fixture(monkeypatch)
    client = Client()
    adapter.control(client, {"operation": "activate"})
    adapter.control_activated -= 1
    assert not adapter.control_status(client)["pending"]
    assert adapter.control_owner is None and packets[-1]["operation"] == "release"


def test_browser_origin_must_match_the_gateway():
    from starlette.websockets import WebSocketDisconnect
    with TestClient(create_app(FakeAdapter())) as api:
        with pytest.raises(WebSocketDisconnect):
            with api.websocket_connect("/ws", headers={"origin": "https://external.example"}):
                pass


def test_websocket_releases_owner_on_disconnect_and_rejects_generic_writes():
    class Controller(FakeAdapter):
        owner = None
        released = False
        release_event = threading.Event()
        def control_status(self, client):
            return {"available": True, "owned": self.owner is client}
        def control(self, client, request):
            self.owner = client
            return self.control_status(client)
        def release_control(self, client):
            if self.owner is client:
                self.owner = None
                self.released = True
                self.release_event.set()
    adapter = Controller()
    with TestClient(create_app(adapter)) as api:
        with api.websocket_connect("/ws") as ws:
            ws.send_json({"v": 1, "kind": "control", "operation": "activate"})
            for _ in range(20):
                packet = ws.receive_json()
                if packet["kind"] == "control_state" and packet.get("owned"): break
            assert packet.get("owned")
            ws.send_json({"v": 1, "kind": "service", "service": "/robot/start"})
            while (packet := ws.receive_json())["kind"] != "error": pass
            assert packet["code"] == "REQUEST_REJECTED"
        assert adapter.release_event.wait(timeout=1)
        assert adapter.released


@pytest.mark.parametrize("factory,local", [("ai", False), ("", True), ("ai", True), ("", False)])
def test_authority_is_not_web_lease(monkeypatch, factory, local):
    adapter, packets = adapter_fixture(monkeypatch)
    adapter.read_only = True
    adapter.control_runtime.update(runtime_mode="real", factory_mode=factory,
                                   factory_mode_valid="true", authority_owned=str(local).lower())
    status = adapter.control_status(Client())
    assert status["factory_mode_valid"] and status["factory_mode"] == factory
    assert status["authority_owned"] == local and not status["owned"]
    assert not packets


@pytest.mark.parametrize("case", ["stale", "multiple", "unknown", "unexpected", "missing", "legacy"])
def test_unreliable_factory_mode_hidden(monkeypatch, case):
    adapter, _ = adapter_fixture(monkeypatch)
    values = adapter.control_runtime
    values.update(runtime_mode="real", factory_mode="ai", factory_mode_valid="true", authority_owned="false")
    if case == "stale":
        adapter.control_received -= 1
    elif case == "multiple":
        adapter.node.get_publishers_info_by_topic = lambda _: [NS(), NS()]
    elif case == "unknown":
        values["factory_mode_valid"] = "false"
    elif case == "unexpected":
        values["runtime_mode"] = "unknown"
    elif case == "missing":
        del values["factory_mode"]
    else:
        del values["authority_owned"]
    status = adapter.control_status(Client())
    assert not status["factory_mode_valid"] and not status["factory_mode"]


@pytest.mark.parametrize("raw,expected", [("0", 0), ("1", 1), ("500", 500), ("", None), ("-1", None)])
def test_factory_fsm_is_independent_of_authority(monkeypatch, raw, expected):
    adapter, packets = adapter_fixture(monkeypatch)
    adapter.control_runtime.update(runtime_mode="real", factory_mode="ai", factory_mode_valid="true",
                                   factory_fsm_id=raw, authority_owned="false")
    state = adapter.control_status(Client())
    assert state["factory_fsm_id"] == expected and state["factory_mode"] == "ai"
    adapter.control_received -= 1
    assert adapter.control_status(Client())["factory_fsm_id"] is None
    assert not packets


@pytest.mark.parametrize("fields", [
    {"axes": [1, 1, 1, -1.1]}, {"axes": [0, 0]}, {"axes": [False] * 4},
    {"keys": -1}, {"keys": 65536}, {"keys": True}, {"keys": 0.0},
    {"action": "align"}, {"operation": "input"},
])
def test_remote_frame_validation(fields):
    with pytest.raises(ValueError):
        control_request({"operation": "remote", "axes": [0] * 4, "keys": 0, **fields})


def test_sim_remote_only_for_confirmed_owner_and_live_sim(monkeypatch, tmp_path):
    import socket
    import struct
    adapter, packets = adapter_fixture(monkeypatch)
    adapter.remote_path = str(tmp_path / "remote")
    adapter.control_runtime.update(runtime_mode="sim", mode="sim", factory_mode="ai",
                                   factory_mode_valid="true", factory_fsm_id="0", authority_owned="false")
    owner, other = Client(), Client()
    request = {"operation": "remote", "keys": 0x40f3, "axes": [-1, .5, 1, -.25]}
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as listener:
        listener.bind(adapter.remote_path)
        listener.settimeout(.2)
        adapter.read_only = True
        state = adapter.control_status(owner)
        assert not state["sim_remote"] and state["factory_fsm_id"] == 0 and state["factory_mode"] == "ai"
        with pytest.raises(ValueError):
            adapter.control(owner, request)
        adapter.read_only = False
        assert adapter.control(owner, {"operation": "activate"})["sim_remote"]
        with pytest.raises(ValueError):
            adapter.control(owner, request)
        adapter.control_runtime["session"] = packets[-1]["session"]
        with pytest.raises(ValueError):
            adapter.control(other, request)
        adapter.control_runtime.update(mode="real", runtime_mode="real")
        with pytest.raises(ValueError):
            adapter.control(owner, request)
        adapter.control_runtime.update(mode="sim", runtime_mode="sim")
        adapter.control(owner, request)
        assert struct.unpack("<Hffff", listener.recv(64)) == (0x40f3, -1, .5, 1, -.25)
        assert packets[-1]["operation"] == "input" and packets[-1]["axes"] == [0] * 4
        assert not any(packets[-1]["buttons"]) and not packets[-1]["shoulders"]
        assert "keys" not in packets[-1]
        adapter.control(owner, control_request(frame()))
        assert listener.recv(64) == b"off"
        adapter.control(owner, request)
        listener.recv(64)
        adapter.release_control(owner)
        assert listener.recv(64) == b"off"
        assert packets[-1]["operation"] == "release"
