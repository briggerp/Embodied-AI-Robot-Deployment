import sys

import numpy as np
import pytest
from arm_acceptance import check


def run(monkeypatch, capsys, tmp_path, name, data):
    path = tmp_path / "log.csv"
    header = ",".join(data)
    np.savetxt(path, np.column_stack(list(data.values())), delimiter=",", header=header, comments="")
    monkeypatch.setattr(sys, "argv", ["check", name, str(path)])
    with pytest.raises(SystemExit) as result:
        check.main()
    return result.value.code, capsys.readouterr().out


@pytest.fixture
def result(monkeypatch, capsys, tmp_path):
    return lambda name, data: run(monkeypatch, capsys, tmp_path, name, data)


def per_joint(name, values):
    return {f"{name}_{joint}": values for joint in range(1, 8)}


def timing(late_share, seconds=600):
    planned = np.arange(seconds * 500 + 1) / 500
    late = np.zeros(len(planned))
    late[: int(late_share * len(planned))] = 0.0015
    return {"planned_s": planned, "actual_s": planned + late}


def test_timing(result):
    assert result("timing", timing(0.005))[0] == 0
    assert result("timing", timing(0.02))[0] == 1
    assert result("timing", timing(0.0, seconds=60))[0] == 1


def test_tracking_uses_worst_joint(result):
    still = np.zeros(1000)
    good = {**per_joint("target", still), **per_joint("position", still + 0.019)}
    assert result("tracking", good)[0] == 0
    code, text = result("tracking", {**good, "position_4": still + 0.021})
    assert code == 1
    assert "joint 4" in text


def test_prediction(result):
    still = np.zeros(1000)
    data = {**per_joint("measured", still), **per_joint("uncalibrated", still + 0.1)}
    assert result("prediction", {**data, **per_joint("calibrated", still + 0.049)})[0] == 0
    assert result("prediction", {**data, **per_joint("calibrated", still - 0.051)})[0] == 1


def test_stop(result):
    mode = np.repeat([1, 2], 600)
    moving = np.concatenate([np.linspace(0, 1, 600), np.full(600, 1.0)])
    assert result("stop", {"mode": mode, **per_joint("position", moving)})[0] == 0
    drifting = np.linspace(0, 1, 1200)
    assert result("stop", {"mode": mode, **per_joint("position", drifting)})[0] == 1
    restarted = np.repeat([1, 2, 1], 400)
    assert result("stop", {"mode": restarted, **per_joint("position", moving)})[0] == 1
    never = np.ones(1200)
    assert result("stop", {"mode": never, **per_joint("position", moving)})[0] == 1


def test_placement(result):
    trial = np.arange(100)
    assert result("placement", {"trial": trial, "error_m": np.where(trial < 90, 0.01, 0.3)})[0] == 0
    assert result("placement", {"trial": trial, "error_m": np.where(trial < 89, 0.01, 0.3)})[0] == 1


def test_unusable_logs_are_not_a_result(result):
    trial = np.arange(99)
    assert "100 different trials" in result("placement", {"trial": trial, "error_m": trial})[0]
    assert "missing columns" in result("tracking", per_joint("target", np.zeros(10)))[0]
    broken = {"trial": np.arange(100), "error_m": np.full(100, np.nan)}
    assert "not numbers" in result("placement", broken)[0]
