"""Tests for run_experiment.py."""
import argparse

import run_experiment


def make_args(**overrides):
    """Build an argparse.Namespace with every attribute defaulting to None."""
    base = dict(config=None, v=None, w=None, dt=None, duration=None, seed=None,
                initial_x=None, initial_y=None, initial_theta=None,
                gps=None, gps_period=None, gps_noise=None, gps_noise_type=None,
                gps_noise_sigma=None, gps_noise_range=None)
    base.update(overrides)
    return argparse.Namespace(**base)


def test_default_config_matches_cpp_defaults():
    cfg = run_experiment.DEFAULT_CONFIG

    pn = cfg["process_noise"]
    assert pn["enabled"] is False
    assert pn["sigma_x"] == 0.1
    assert pn["sigma_y"] == 0.1
    assert pn["sigma_theta"] == 0.1

    est = cfg["estimator"]
    assert est["enabled"] is False
    assert est["type"] == "ekf"
    assert est["q_x"] == 0.1
    assert est["q_y"] == 0.1
    assert est["q_theta"] == 0.1
    assert est["p0_x"] == 1.0
    assert est["p0_y"] == 1.0
    assert est["p0_theta"] == 0.5
    assert "output" in est
    # r_x / r_y must stay absent: "unset" means "derive R from the GPS noise
    # covariance", so writing them into the saved config would change behavior.
    assert "r_x" not in est
    assert "r_y" not in est

    noise = cfg["sensors"]["gps"]["noise"]
    assert noise["spike_probability"] == 0.05
    assert noise["spike_sigma"] == 1.0


def _noise_config(types):
    """A minimal config whose GPS noise section carries every parameter."""
    return {
        "sensors": {
            "gps": {
                "noise": {
                    "types": types,
                    "sigma": 0.1,
                    "range": 0.2,
                    "spike_probability": 0.05,
                    "spike_sigma": 1.0,
                }
            }
        }
    }


def test_prune_removes_inactive_noise_params():
    # gaussian only: the uniform and spike parameters are inactive.
    noise = run_experiment.prune_inactive_noise_params(
        _noise_config(["gaussian"]))["sensors"]["gps"]["noise"]
    assert "range" not in noise
    assert "spike_probability" not in noise
    assert "spike_sigma" not in noise
    assert "sigma" in noise

    # uniform only: the gaussian and spike parameters are inactive.
    noise = run_experiment.prune_inactive_noise_params(
        _noise_config(["uniform"]))["sensors"]["gps"]["noise"]
    assert "sigma" not in noise
    assert "spike_probability" not in noise
    assert "spike_sigma" not in noise
    assert "range" in noise

    # spike only: the gaussian and uniform parameters are inactive,
    # the spike parameters stay.
    noise = run_experiment.prune_inactive_noise_params(
        _noise_config(["spike"]))["sensors"]["gps"]["noise"]
    assert "sigma" not in noise
    assert "range" not in noise
    assert "spike_probability" in noise
    assert "spike_sigma" in noise

    # gaussian + uniform: both stay; spike parameters are still inactive.
    noise = run_experiment.prune_inactive_noise_params(
        _noise_config(["gaussian", "uniform"]))["sensors"]["gps"]["noise"]
    assert "sigma" in noise
    assert "range" in noise
    assert "spike_probability" not in noise
    assert "spike_sigma" not in noise


def test_effective_config_is_reproducible():
    cfg = run_experiment.build_effective_config(make_args())
    noise = cfg["sensors"]["gps"]["noise"]
    types = noise["types"]
    # Every noise parameter present in the saved config must have its type
    # listed, or the C++ parser rejects the config on re-run.
    required_type = {"sigma": "gaussian", "range": "uniform",
                     "spike_probability": "spike", "spike_sigma": "spike"}
    for param, needed in required_type.items():
        if param in noise:
            assert needed in types