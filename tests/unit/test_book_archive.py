"""Check the experiment plan without connecting to a simulator or training a policy."""

import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2] / "case_studies"


def script(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "scripts" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def normalise_paths(config):
    config = dict(config)
    for key in ("model", "file", "model_path"):
        if config.get(key):
            config[key] = Path(config[key]).name
    if "residual" in config:
        config["residual"] = normalise_paths(config["residual"])
    return config


def test_flight_matrix(monkeypatch):
    pytest.importorskip("osqp")
    driver = script("run_experiments")
    driver.C = driver.load_controller_configs()
    driver.args = SimpleNamespace(output=ROOT / "models")
    expected = json.loads((ROOT / "protocol.json").read_text())["flights"]
    seen = set()

    def check(name, method, config, runtime, factory=None, seed=0, label=None):
        if driver.args.stage == "full":
            name = "ii1_full_" + name.replace("-", "_")
        assert name not in seen
        seen.add(name)
        flight = expected[name]
        assert (method, seed) == (flight["method"], flight["seed"])
        assert runtime == flight["task"], name
        assert normalise_paths(config) == normalise_paths(flight["controller"]), name
        if "model" in config:
            assert Path(config["model"]).is_file()

    monkeypatch.setattr(driver, "fly", check)
    monkeypatch.setattr(driver, "prime", lambda altitude: None)
    monkeypatch.setattr("iet_ch5.learning.wind.fit", lambda output: None)
    for stage in ("collect", "wind", "rl", "classic", "matched", "repeat_archive", "full"):
        driver.args.stage = stage
        getattr(driver, stage)()
    assert seen == set(expected)
    assert len(seen) == 70


def test_summary_matches_archive(tmp_path):
    module = script("summarize")
    module.ROOT = tmp_path
    for name in ("protocol.json", "data"):
        (tmp_path / name).symlink_to(ROOT / name, target_is_directory=name == "data")
    measured = module.summarize()
    archive = json.loads((ROOT / "summary.json").read_text())

    def compare(actual, expected):
        if isinstance(expected, dict):
            assert actual.keys() == expected.keys()
            for key, value in expected.items():
                compare(actual[key], value)
        elif isinstance(expected, float):
            assert actual == pytest.approx(expected, abs=1e-11, rel=1e-9)
        else:
            assert actual == expected

    compare(measured, archive)
    timings = []
    for condition in ("calm", "crosswind"):
        for seed in (731, 732, 733):
            with np.load(ROOT / "data" / f"ii2_{condition}_0_{seed}.npz") as flight:
                timings.extend(flight["actor_ms"])
    pooled = measured["pooled_ms"]["actor"]
    np.testing.assert_allclose(
        [pooled["median"], pooled["p95"], pooled["max"]], np.percentile(timings, [50, 95, 100])
    )
