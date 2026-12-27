"""Zustandspruefung vor der Ausfuehrung und Lauf-Watchdog."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

import hexapod.server.worker as worker_mod
from hexapod.server.motion_control import MotionController
from hexapod.server.worker import RobotWorker


@pytest.fixture
def worker(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> RobotWorker:
    """Worker ohne Thread; Motion schaltet nur Zustaende, bewegt nichts."""
    monkeypatch.setenv("HEXAPOD_STATE_FILE", str(tmp_path / "state"))
    monkeypatch.delenv("HEXAPOD_WALK_TIMEOUT_S", raising=False)
    w = RobotWorker("egal.yaml")
    robot: Any = object()
    w._robot = robot
    w._motion = MotionController(robot)
    return w


@pytest.fixture
def clock(monkeypatch: pytest.MonkeyPatch) -> list[float]:
    now = [100.0]
    monkeypatch.setattr(worker_mod.time, "monotonic", lambda: now[0])
    return now


def test_second_power_up_is_dropped(
    worker: RobotWorker, monkeypatch: pytest.MonkeyPatch
) -> None:
    calls: list[str] = []
    monkeypatch.setattr(worker_mod, "power_up", lambda _r: calls.append("power_up"))
    worker.enqueue({"action": "power_up"})
    worker.enqueue({"action": "power_up"})  # Doppelklick, Zustand noch "off"
    worker._drain_commands()
    assert calls == ["power_up"]
    assert worker._last_command is not None
    assert worker._last_command["ok"] is False


def test_walk_queued_before_lie_down_finishes_is_dropped(
    worker: RobotWorker, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(worker_mod, "lie_down", lambda _r: None)
    worker._robot_state = "standing"
    worker.enqueue({"action": "lie_down"})
    worker.enqueue({"action": "walk", "vx": 30.0})
    worker._drain_commands()
    assert worker._robot_state == "lying"
    assert worker._motion is not None and not worker._motion.is_walking


def test_watchdog_stops_without_new_walk(worker: RobotWorker, clock: list[float]) -> None:
    worker._robot_state = "standing"
    worker.enqueue({"action": "walk", "vx": 30.0})
    worker._drain_commands()
    assert worker._motion is not None
    clock[0] += 0.9
    worker._walk_watchdog()
    assert worker._motion.is_walking
    clock[0] += 0.2
    worker._walk_watchdog()
    assert not worker._motion.is_walking
    assert worker._robot_state == "standing"


def test_repeated_walk_keeps_going(worker: RobotWorker, clock: list[float]) -> None:
    worker._robot_state = "standing"
    for _ in range(5):
        worker.enqueue({"action": "walk", "vx": 30.0})
        worker._drain_commands()
        clock[0] += 0.8
        worker._walk_watchdog()
    assert worker._motion is not None and worker._motion.is_walking


@pytest.mark.parametrize(
    ("raw", "expected"),
    [("2.5", 2.5), ("0", 1.0), ("-1", 1.0), ("nan", 1.0), ("inf", 1.0), ("x", 1.0)],
)
def test_timeout_env(monkeypatch: pytest.MonkeyPatch, raw: str, expected: float) -> None:
    monkeypatch.setenv("HEXAPOD_WALK_TIMEOUT_S", raw)
    assert worker_mod._walk_timeout_from_env() == expected
