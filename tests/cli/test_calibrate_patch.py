"""patch_yaml muss den Bus beachten -- Kanalnummern gibt es doppelt."""

from __future__ import annotations

from pathlib import Path

import yaml

from hexapod.cli.calibrate import patch_yaml


def test_only_servo_on_given_bus_changes(tmp_path: Path) -> None:
    source = yaml.safe_load(Path("config/robot.yaml").read_text(encoding="utf-8"))
    target = tmp_path / "robot.yaml"
    for want in source["servos"]:
        target.write_text(yaml.dump(source, sort_keys=False), encoding="utf-8")
        patch_yaml(target, want["bus"], want["channel"], 1234.5)
        after = yaml.safe_load(target.read_text(encoding="utf-8"))["servos"]
        changed = [(a["bus"], a["channel"]) for a, b in
                   zip(after, source["servos"], strict=True) if a != b]
        assert changed == [(want["bus"], want["channel"])]
