"""Failsafe der CRSF-Bruecke: nach Signalverlust halt -- und kein walk mehr.

Regression: die letzten Knueppelwerte blieben gueltig, daher folgte auf den
halt sofort wieder ein walk und der Roboter lief weiter.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from typing import Any

import pytest

SCRIPT = Path(__file__).parents[2] / "tools" / "hexapod_crsf.py"


class _Ende(BaseException):
    """Beendet die Endlosschleife des Skripts."""


def _run(
    monkeypatch: pytest.MonkeyPatch, *, signal_until: float, end: float,
    lost_halts: int = 0,
) -> list[tuple[float, str]]:
    """Laesst main() mit Fake-Uhr laufen: Vollausschlag vor, danach Funkstille."""
    now = [1000.0]
    sent: list[tuple[float, str]] = []
    to_lose = [lost_halts]

    class Session:
        def post(self, _url: str, json: dict[str, Any], timeout: float) -> None:
            sent.append((now[0] - 1000.0, json["action"]))
            if json["action"] == "halt" and to_lose[0] > 0:
                to_lose[0] -= 1
                raise OSError("WLAN weg")

    class Serial:
        def __init__(self, *_a: Any, **_k: Any) -> None: ...

        def read(self, _n: int) -> bytes:
            now[0] += 0.004
            t = now[0] - 1000.0
            if t > end:
                raise _Ende
            if t > signal_until:
                return b""
            channels = [992] * 16
            channels[1] = 1811  # vx voll vorwaerts
            bits = sum(c << (11 * i) for i, c in enumerate(channels))
            body = bytes([0x16]) + bits.to_bytes(22, "little")
            return bytes([0xEE, 24]) + body + bytes([mod.crc8(body)])

    requests = ModuleType("requests")
    requests.Session = Session  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "requests", requests)
    spec = importlib.util.spec_from_file_location("hexapod_crsf", SCRIPT)
    assert spec is not None and spec.loader is not None
    mod: Any = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.serial = SimpleNamespace(Serial=Serial)
    mod.time = SimpleNamespace(time=lambda: now[0], sleep=lambda _s: None)
    monkeypatch.setattr(sys, "argv", ["hexapod_crsf.py"])
    with pytest.raises(_Ende):
        mod.main()
    return sent


def test_signal_loss_stops_for_good(monkeypatch: pytest.MonkeyPatch) -> None:
    sent = _run(monkeypatch, signal_until=0.3, end=3.0)
    halts = [i for i, (_, a) in enumerate(sent) if a == "halt"]
    assert len(halts) == 1
    assert "walk" in [a for _, a in sent[: halts[0]]]
    assert "walk" not in [a for _, a in sent[halts[0]:]]
    assert sent[halts[0]][0] < 1.0


def test_lost_halt_is_retried(monkeypatch: pytest.MonkeyPatch) -> None:
    sent = _run(monkeypatch, signal_until=0.3, end=3.0, lost_halts=2)
    assert [a for _, a in sent].count("halt") == 3
    assert sent[-1][1] == "halt"
