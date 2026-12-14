"""Offline ROS regressions. Run a scenario with --workspace pointing to the installed workspace."""

import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time


def stop(process):
    if process is None:
        return
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        if process.poll() is not None:
            return
        process.send_signal(sig)
        try:
            process.wait(timeout=1)
            return
        except subprocess.TimeoutExpired:
            continue
    raise RuntimeError("Own child exceeded cleanup deadline")


def launcher(ws):
    log = ws / f"evidence/launcher-cleanup-{int(time.time() * 1000000)}.log"
    env = os.environ.copy()
    env.update(ANAKIN_WS=str(ws), ROS_DOMAIN_ID="95")
    children = []
    launcher = None
    with log.open("w") as out:
        try:
            launcher = subprocess.Popen(
                [
                    str(ws.parent / "anakin_env/scripts/integration_run.sh"),
                    "--offline-test",
                ],
                env=env,
                stdout=out,
                stderr=subprocess.STDOUT,
            )
            mc = None
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline and launcher.poll() is None:
                child_file = Path(f"/proc/{launcher.pid}/task/{launcher.pid}/children")
                if child_file.exists():
                    children = [int(v) for v in child_file.read_text().split()]
                    for pid in children:
                        try:
                            exe = os.readlink(f"/proc/{pid}/exe")
                        except FileNotFoundError:
                            continue
                        if exe.endswith("/anakin_mc_node"):
                            mc = pid
                if mc is not None:
                    break
                time.sleep(0.02)
            if mc is None:
                raise RuntimeError("Own MC child was not found")
            os.kill(mc, signal.SIGSTOP)
            started = time.monotonic()
            launcher.send_signal(signal.SIGTERM)
            code = launcher.wait(timeout=5)
            elapsed = time.monotonic() - started
            if code != 143 or elapsed >= 4.5:
                raise RuntimeError(
                    f"Unbounded/incorrect launcher exit: code={code} elapsed={elapsed}"
                )
            survivors = [pid for pid in children if Path(f"/proc/{pid}").exists()]
            if survivors:
                raise RuntimeError(
                    f"Owned children survived launcher cleanup: {survivors}"
                )
            print(
                f"PASS stopped own MC: launcher_exit={code}, cleanup_seconds={elapsed:.3f}, survivors=0, log={log}"
            )
        finally:
            if launcher is not None and launcher.poll() is None:
                launcher.kill()
                launcher.wait(timeout=1)
                for pid in children:
                    try:
                        os.kill(pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass


def protocol(ws):
    prefix = ws / "install/anakin_env"
    sdk = ws / "install/anakin_sdk"
    out = ws / f"evidence/protocol-regression-{int(time.time() * 1000000)}"
    out.mkdir(exist_ok=True)
    env = os.environ.copy()
    env.update(
        ROS_LOCALHOST_ONLY="1",
        RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
        AMENT_PREFIX_PATH=f"{sdk}:{prefix}:/opt/ros/humble",
        LD_LIBRARY_PATH=f"{sdk}/lib:/opt/ros/humble/lib",
        ANAKIN_WS=str(ws),
        ANAKIN_PREFIX=str(prefix),
    )
    for case_index, (case, expected_code) in enumerate(
        [("normal", 0), ("failed_tail", 1), ("stale_tail", 1), ("restart", 1)]
    ):
        env["ROS_DOMAIN_ID"] = str(96 + case_index)
        with (
            (out / f"{case}.fixture.log").open("w") as fixture_log,
            (out / f"{case}.env.log").open("w") as node_log,
        ):
            fixture = subprocess.Popen(
                [
                    str(prefix / "lib/anakin_env/anakin_env_protocol_fixture"),
                    "--ros-args",
                    "-p",
                    f"fault:={case}",
                ],
                env=env,
                stdout=fixture_log,
                stderr=subprocess.STDOUT,
            )
            node = None
            try:
                node = subprocess.Popen(
                    [
                        str(prefix / "lib/anakin_env/anakin_env_node"),
                        "--ros-args",
                        "-p",
                        "duration:=3.5",
                        "-p",
                        f"demo_switch:={'true' if case == 'normal' else 'false'}",
                    ],
                    env=env,
                    stdout=node_log,
                    stderr=subprocess.STDOUT,
                )
                code = node.wait(timeout=8)
                if code != expected_code:
                    raise RuntimeError(f"{case}: exit {code}, expected {expected_code}")
            finally:
                stop(node)
                stop(fixture)
        text = (out / f"{case}.env.log").read_text()
        if case == "normal":
            if "completed_modes=3" not in text or "epoch=3" not in text:
                raise RuntimeError(
                    "motion_done did not cause an env-owned new-epoch fallback"
                )
        elif "Local stop latched" not in text or "success=false" not in text:
            raise RuntimeError(f"{case}: terminal failure was not latched")
        print(f"PASS {case}: exit={code}")


def restart(ws):
    out = ws / "evidence" / f"restart-regression-{time.time_ns()}"
    out.mkdir()
    env = os.environ.copy()
    env.update(
        ANAKIN_WS=str(ws),
        ROS_DOMAIN_ID="194",
        ROS_LOCALHOST_ONLY="1",
        RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
        AMENT_PREFIX_PATH=f"{ws}/install/anakin_sdk:{ws}/install/anakin_env:/opt/ros/humble",
        LD_LIBRARY_PATH=f"{ws}/install/anakin_sdk/lib:{ws}/install/anakin_env/lib:/opt/ros/humble/lib",
    )
    mc_env = env.copy()
    mc_env["ANAKIN_PREFIX"] = str(ws / "install/anakin_mc")
    env_env = env.copy()
    env_env["ANAKIN_PREFIX"] = str(ws / "install/anakin_env")
    server = None
    node = None
    sessions = []
    with (out / "mc.log").open("w") as log:
        try:
            server = subprocess.Popen(
                [str(ws.parent / "anakin_mc/em_run.sh")],
                env=mc_env,
                stdout=log,
                stderr=subprocess.STDOUT,
            )
            original_pid = server.pid
            for run in range(2):
                with (out / f"env-{run}.log").open("w") as node_log:
                    node = subprocess.Popen(
                        [
                            str(
                                ws / "install/anakin_env/lib/anakin_env/anakin_env_node"
                            ),
                            "--ros-args",
                            "-p",
                            "duration:=2.0",
                        ],
                        env=env_env,
                        stdout=node_log,
                        stderr=subprocess.STDOUT,
                    )
                    code = node.wait(timeout=7)
                if code:
                    raise RuntimeError(f"env restart {run} exited {code}")
                text = (out / f"env-{run}.log").read_text()
                match = re.search(r"session ([0-9a-f]{32})", text)
                if not match or "success=true" not in text or "epoch=1" not in text:
                    raise RuntimeError(
                        "Fresh env session did not complete its own new transaction"
                    )
                sessions.append(match.group(1))
                if server.poll() is not None or server.pid != original_pid:
                    raise RuntimeError("MC was restarted, invalidating discovery test")
                time.sleep(0.2)
            if sessions[0] == sessions[1]:
                raise RuntimeError("Session identity was reused")
            result = {
                "pass": True,
                "same_mc_pid": original_pid,
                "fresh_sessions": sessions,
                "sdk_channels": False,
            }
            (out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
            print(
                f"PASS fresh env session reconnects to retained nonempty MC journal; evidence={out}"
            )
        finally:
            stop(node)
            stop(server)


if __name__ == "__main__":
    scenarios = {"launcher": launcher, "protocol": protocol, "restart": restart}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=scenarios)
    parser.add_argument("--workspace", type=Path, required=True)
    args = parser.parse_args()
    workspace = args.workspace.resolve(strict=True)
    (workspace / "evidence").mkdir(exist_ok=True)
    scenarios[args.scenario](workspace)
