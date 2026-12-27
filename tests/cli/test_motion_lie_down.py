"""lie-down/stance per CLI an einem bereits stehenden Roboter.

Regression: jeder CLI-Aufruf startet mit einem frischen Modell (Beine
gestreckt). Ohne Abgleich warf lie_down sofort UnreachableError -- und das
Aufräumen schaltete danach die Servos des STEHENDEN Roboters ab.
"""

from __future__ import annotations

import time
from pathlib import Path

import pytest
import typer

from hexapod.cli import motion
from hexapod.robot import Hexapod

from ..robot.conftest import sim_hexapod  # noqa: F401


class Aufbau:
    """Frisch geöffneter Roboter, dessen Servos schon Pulse führen (oder nicht)."""

    def __init__(self, robot: Hexapod, monkeypatch: pytest.MonkeyPatch) -> None:
        self.robot = robot
        self.disable: list[bool] = []
        self.sent: list[dict[str, dict[int, float]]] = []
        monkeypatch.setattr(motion, "_open_robot", lambda _config: robot)
        monkeypatch.setattr(time, "sleep", lambda _s: None)
        close, send = robot.close, robot._send

        def spy_close(*, disable: bool = True) -> None:
            self.disable.append(disable)
            close(disable=disable)

        def spy_send(by_bus: dict[str, dict[int, float]]) -> None:
            self.sent.append(by_bus)
            send(by_bus)

        monkeypatch.setattr(robot, "close", spy_close)
        monkeypatch.setattr(robot, "_send", spy_send)

    def stehend(self) -> None:
        """Hardware in Standpose, Modell aber wie frisch gestartet."""
        fresh = Hexapod(self.robot.config)
        fresh.stance()
        for bus, driver in fresh.drivers.items():
            for ch in range(self.robot.config.get_bus(bus).num_channels):
                us = driver.get_position(ch)
                if us > 0:
                    self.robot.drivers[bus].set_position(ch, us)


@pytest.fixture
def aufbau(sim_hexapod: Hexapod, monkeypatch: pytest.MonkeyPatch) -> Aufbau:  # noqa: F811
    return Aufbau(sim_hexapod, monkeypatch)


def test_lie_down_from_standing_moves_then_releases(aufbau: Aufbau) -> None:
    aufbau.stehend()
    start = {
        (bus, ch): d.get_position(ch)
        for bus, d in aufbau.robot.drivers.items()
        for ch in range(aufbau.robot.config.get_bus(bus).num_channels)
    }
    motion.cmd_lie_down(Path("egal"))
    assert aufbau.disable == [True]
    assert aufbau.sent
    # Kein Sprung: aufeinanderfolgende Pulse bleiben dicht beieinander.
    for by_bus in aufbau.sent:
        for bus, chans in by_bus.items():
            for ch, us in chans.items():
                assert abs(us - start[(bus, ch)]) < 40.0
                start[(bus, ch)] = us


def test_stance_from_standing_works(aufbau: Aufbau) -> None:
    aufbau.stehend()
    motion.cmd_stance(Path("egal"))
    assert aufbau.disable == [False]


def test_failed_lie_down_keeps_servos_powered(
    aufbau: Aufbau, monkeypatch: pytest.MonkeyPatch
) -> None:
    aufbau.stehend()

    def kaputt(_robot: Hexapod) -> None:
        raise RuntimeError("mitten im Absenken")

    monkeypatch.setattr("hexapod.gait.posture.lie_down", kaputt)
    with pytest.raises(RuntimeError):
        motion.cmd_lie_down(Path("egal"))
    assert aufbau.disable == [False]


@pytest.mark.parametrize("cmd", [motion.cmd_lie_down, motion.cmd_stance])
def test_without_pulse_nothing_moves(aufbau: Aufbau, cmd) -> None:  # type: ignore[no-untyped-def]
    with pytest.raises(typer.Exit):
        cmd(Path("egal"))
    assert aufbau.sent == []
