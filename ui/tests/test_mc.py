import json
import socket
from concurrent.futures import ThreadPoolExecutor

import pytest
from fastapi.testclient import TestClient

from gateway.server import create_app
from test_gateway import FakeAdapter

BASE = "http://127.0.0.1:8765"
HEADERS = {"Origin": BASE, "X-Anakin-MC": "start"}


def client(host="127.0.0.1"):
    return TestClient(create_app(FakeAdapter()), base_url=BASE, client=(host, 1234))


def test_mc_unavailable_without_supervisor(monkeypatch):
    monkeypatch.delenv("ANAKIN_MC_SOCKET", raising=False)
    with client() as api:
        assert api.get("/api/mc").status_code == 404
        assert api.post("/api/mc", headers=HEADERS).status_code in (404, 405)


def test_mc_only_local_same_origin_fixed_commands(monkeypatch, tmp_path):
    path = str(tmp_path / "mc.sock")
    monkeypatch.setenv("ANAKIN_MC_SOCKET", path)
    monkeypatch.setenv("TELEMETRY_READ_ONLY", "1")
    with client("192.168.1.1") as api:
        assert api.post("/api/mc", headers=HEADERS).status_code == 403
    with client() as api:
        assert api.post("/api/mc").status_code == 403
        assert api.post("/api/mc", headers={"origin": BASE}).status_code == 403
        assert api.post("/api/mc", headers={**HEADERS, "Origin": "http://bad"}).status_code == 403
        assert api.get("/api/mc", headers={"host": "bad"}).status_code == 403
        assert api.post("/api/mc", headers=HEADERS, json={"cmd": "x"}).status_code == 400
        assert api.get("/api/mc").status_code == 503

        with socket.socket(socket.AF_UNIX) as listener, ThreadPoolExecutor(1) as pool:
            listener.bind(path)
            listener.listen()
            listener.settimeout(3)

            def exchange(expected, state):
                conn, _ = listener.accept()
                with conn:
                    assert conn.makefile("rb").readline() == expected
                    conn.sendall(json.dumps({"state": state}).encode() + b"\n")

            job = pool.submit(exchange, b"status\n", "stopped")
            assert api.get("/api/mc").json()["state"] == "stopped"
            job.result()
            job = pool.submit(exchange, b"start\n", "starting")
            assert api.post("/api/mc", headers=HEADERS).json()["state"] == "starting"
            job.result()


def test_read_only_rejects_web_control(monkeypatch):
    monkeypatch.setenv("TELEMETRY_READ_ONLY", "1")
    adapter = FakeAdapter()
    adapter.control = lambda *args: pytest.fail("control must never be called")
    with TestClient(create_app(adapter)) as api:
        assert api.get("/api/health").json()["read_only"]
        with api.websocket_connect("/ws") as ws:
            assert ws.receive_json()["read_only"]
            ws.send_json({"kind": "control", "operation": "activate", "v": 1})
            while (packet := ws.receive_json())["kind"] != "error":
                pass
            assert packet["code"] == "CONTROL_REJECTED"


def test_log_is_local_bounded_and_independent_of_start(monkeypatch, tmp_path):
    monkeypatch.delenv("ANAKIN_MC_SOCKET", raising=False)
    path = tmp_path / "MC.log"
    monkeypatch.setenv("ANAKIN_MC_LOG", str(path))
    url = "/api/mc/logs"
    with client() as api:
        assert api.get("/api/mc").status_code == 404
        assert api.get(url).json() == {"lines": [], "truncated": False}
        assert api.get(url + "?file=other").status_code == 400
        assert api.get(url, headers={"origin": "https://bad"}).status_code == 403
        path.write_text("old\n" * 1000 + "\x1b[31mMC 启动失败\x1b[0m\n")
        result = api.get(url)
        assert result.headers["cache-control"] == "no-store"
        assert result.json()["lines"][-1] == "MC 启动失败"
        assert len(result.json()["lines"]) == 300 and result.json()["truncated"]
        path.write_bytes(b"a" * 100000 + b"\xff")
        assert len(api.get(url).json()["lines"][0]) == 65536
        path.unlink()
        path.symlink_to(__file__)
        assert api.get(url).status_code == 503
