"""Tests for run_experiment.py."""
import argparse
from pathlib import Path

import pytest

import run_experiment


def make_args(**overrides):
    """Build an argparse.Namespace with every attribute defaulting to None."""
    base = dict(config=None, v=None, w=None, dt=None, duration=None, seed=None,
                simulator_integrator=None,
                initial_x=None, initial_y=None, initial_theta=None,
                out=None,
                process_noise=None, process_noise_sigma_x=None,
                process_noise_sigma_y=None, process_noise_sigma_theta=None,
                gps=None, gps_period=None, gps_noise=None, gps_noise_type=None,
                gps_noise_sigma=None, gps_noise_range=None,
                gps_noise_spike_probability=None, gps_noise_spike_sigma=None,
                gps_out=None,
                robot_wheel_radius=None, robot_track_width=None,
                robot_counts_per_revolution=None,
                encoders=None, encoders_period=None, encoders_out=None,
                estimator=None, estimator_type=None, estimator_integrator=None,
                estimator_q_x=None, estimator_q_y=None, estimator_q_theta=None,
                estimator_r_x=None, estimator_r_y=None,
                estimator_p0_x=None, estimator_p0_y=None, estimator_p0_theta=None,
                estimator_out=None,
                metrics_out=None)
    base.update(overrides)
    return argparse.Namespace(**base)


def test_default_config_matches_cpp_defaults():
    cfg = run_experiment.DEFAULT_CONFIG

    sim = cfg["simulator"]
    assert sim["integrator"] == "exact"

    pn = cfg["process_noise"]
    assert pn["enabled"] is False
    assert pn["sigma_x"] == 0.1
    assert pn["sigma_y"] == 0.1
    assert pn["sigma_theta"] == 0.1

    est = cfg["estimator"]
    assert est["enabled"] is False
    assert est["type"] == "ekf"
    assert est["integrator"] == "rk4"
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

    robot = cfg["robot"]
    assert robot["wheel_radius"] == 0.05
    assert robot["track_width"] == 0.30
    assert robot["counts_per_revolution"] == 500

    enc = cfg["sensors"]["encoders"]
    assert enc["enabled"] is True
    assert enc["period"] == 0.02
    assert enc["output"]["format"] == "csv"
    assert enc["output"]["path"] == "encoders.csv"

    metrics = cfg["metrics"]
    assert metrics["format"] == "csv"
    assert metrics["path"] == "metrics.csv"

    noise = cfg["sensors"]["gps"]["noise"]
    assert noise["spike_probability"] == 0.05
    assert noise["spike_sigma"] == 1.0


def test_integrator_defaults_reach_saved_config():
    # No integrator flags: the saved config records the C++ defaults
    # explicitly, so a re-run is not affected by future C++ default changes.
    cfg = run_experiment.build_effective_config(make_args())
    assert cfg["simulator"]["integrator"] == "exact"
    assert cfg["estimator"]["integrator"] == "rk4"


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


# Each GPS noise parameter and the type it requires. Mirrors the C++ rule
# that a parameter key whose type is missing from "types" is rejected.
_PARAM_TYPES = {"sigma": "gaussian", "range": "uniform",
                "spike_probability": "spike", "spike_sigma": "spike"}


def _assert_noise_params_consistent(noise):
    """Every parameter present must have its type listed in "types"."""
    for param, needed in _PARAM_TYPES.items():
        if param in noise:
            assert needed in noise["types"], (
                f"{param} present but {needed!r} not in types "
                f"{noise['types']}: the C++ parser would reject this config"
            )


def test_effective_config_is_reproducible():
    cfg = run_experiment.build_effective_config(make_args())
    _assert_noise_params_consistent(cfg["sensors"]["gps"]["noise"])


@pytest.mark.parametrize("types_str", [
    "gaussian", "uniform", "spike",
    "gaussian+uniform", "gaussian+spike", "uniform+spike",
    "gaussian+uniform+spike",
])
def test_effective_config_is_reproducible_for_each_noise_type(types_str):
    # The invariant must hold for every noise-type combination the runner
    # accepts, not just the default: a saved config that still carries an
    # inactive parameter fails on re-run (check_noise_param_consistency).
    cfg = run_experiment.build_effective_config(
        make_args(gps_noise_type=types_str))
    noise = cfg["sensors"]["gps"]["noise"]
    # Guard against a vacuous pass: the CLI types string must reach the
    # config, or the invariant would hold trivially for the wrong types.
    assert noise["types"] == types_str.split("+")
    _assert_noise_params_consistent(noise)


def _has_pair(cmd, flag, value):
    """True if *cmd* contains *flag* immediately followed by *value*."""
    return any(cmd[i] == flag and i + 1 < len(cmd) and cmd[i + 1] == value
               for i in range(len(cmd)))


# Every new flag with a distinctive value, as (flag, value) pairs.
_NEW_FLAG_PAIRS = [
    ("--out", "none"),
    ("--process-noise", "on"),
    ("--process-noise-sigma-x", "0.5"),
    ("--process-noise-sigma-y", "0.6"),
    ("--process-noise-sigma-theta", "0.7"),
    ("--gps-noise-spike-probability", "0.1"),
    ("--gps-noise-spike-sigma", "2.0"),
    ("--gps-out", "none"),
    ("--estimator", "on"),
    ("--estimator-type", "kf"),
    ("--estimator-q-x", "0.2"),
    ("--estimator-q-y", "0.3"),
    ("--estimator-q-theta", "0.4"),
    ("--estimator-r-x", "0.15"),
    ("--estimator-r-y", "0.25"),
    ("--estimator-p0-x", "1.5"),
    ("--estimator-p0-y", "2.5"),
    ("--estimator-p0-theta", "0.75"),
    ("--estimator-out", "none"),
    ("--metrics-out", "none"),
    ("--simulator-integrator", "euler"),
    ("--estimator-integrator", "euler"),
    ("--robot-wheel-radius", "0.04"),
    ("--robot-track-width", "0.35"),
    ("--robot-counts-per-revolution", "600.0"),
    ("--encoders", "off"),
    ("--encoders-period", "0.05"),
    ("--encoders-out", "none"),
]

_NEW_FLAG_OVERRIDES = dict(
    out="none",
    process_noise="on",
    process_noise_sigma_x=0.5,
    process_noise_sigma_y=0.6,
    process_noise_sigma_theta=0.7,
    gps_noise_spike_probability=0.1,
    gps_noise_spike_sigma=2.0,
    gps_out="none",
    estimator="on",
    estimator_type="kf",
    estimator_q_x=0.2,
    estimator_q_y=0.3,
    estimator_q_theta=0.4,
    estimator_r_x=0.15,
    estimator_r_y=0.25,
    estimator_p0_x=1.5,
    estimator_p0_y=2.5,
    estimator_p0_theta=0.75,
    estimator_out="none",
    metrics_out="none",
    simulator_integrator="euler",
    estimator_integrator="euler",
    robot_wheel_radius=0.04,
    robot_track_width=0.35,
    robot_counts_per_revolution=600.0,
    encoders="off",
    encoders_period=0.05,
    encoders_out="none",
)


def test_build_command_passes_new_flags_only_when_given():
    cmd = run_experiment.build_command(Path("/bin/true"),
                                       make_args(**_NEW_FLAG_OVERRIDES),
                                       Path("/tmp/run"))
    for flag, value in _NEW_FLAG_PAIRS:
        assert _has_pair(cmd, flag, value), f"missing {flag} {value} in {cmd}"

    # Unset flags must not appear at all.
    cmd = run_experiment.build_command(Path("/bin/true"), make_args(),
                                       Path("/tmp/run"))
    for flag, _ in _NEW_FLAG_PAIRS:
        assert flag not in cmd, f"unexpected {flag} in {cmd}"


def test_build_command_forces_estimator_output_into_run_dir():
    # --estimator-output is not a runner flag; the command always forces it
    # into the run directory, like --output and --gps-output.
    cmd = run_experiment.build_command(Path("/bin/true"), make_args(),
                                       Path("/tmp/run"))
    assert _has_pair(cmd, "--estimator-output", "/tmp/run/estimate.csv")


def test_build_command_forces_metrics_output_into_run_dir():
    # --metrics-output is not a runner flag; the command always forces it
    # into the run directory, like --output, --gps-output and
    # --estimator-output.
    cmd = run_experiment.build_command(Path("/bin/true"), make_args(),
                                       Path("/tmp/run"))
    assert _has_pair(cmd, "--metrics-output", "/tmp/run/metrics.csv")


def test_build_command_forces_encoders_output_into_run_dir():
    # --encoders-output is not a runner flag; the command always forces it
    # into the run directory, like --output, --gps-output, --estimator-output
    # and --metrics-output.
    cmd = run_experiment.build_command(Path("/bin/true"), make_args(),
                                       Path("/tmp/run"))
    assert _has_pair(cmd, "--encoders-output", "/tmp/run/encoders.csv")


def test_build_effective_config_maps_new_overrides():
    # spike parameters survive pruning only with "spike" in types.
    args = make_args(gps_noise_type="spike", **_NEW_FLAG_OVERRIDES)
    cfg = run_experiment.build_effective_config(args)

    assert cfg["simulator"]["integrator"] == "euler"
    assert cfg["output"]["format"] == "none"

    pn = cfg["process_noise"]
    assert pn["enabled"] is True
    assert pn["sigma_x"] == 0.5
    assert pn["sigma_y"] == 0.6
    assert pn["sigma_theta"] == 0.7

    noise = cfg["sensors"]["gps"]["noise"]
    assert noise["spike_probability"] == 0.1
    assert noise["spike_sigma"] == 2.0
    assert cfg["sensors"]["gps"]["output"]["format"] == "none"

    est = cfg["estimator"]
    assert est["enabled"] is True
    assert est["type"] == "kf"
    assert est["integrator"] == "euler"
    assert est["q_x"] == 0.2
    assert est["q_y"] == 0.3
    assert est["q_theta"] == 0.4
    assert est["r_x"] == 0.15
    assert est["r_y"] == 0.25
    assert est["p0_x"] == 1.5
    assert est["p0_y"] == 2.5
    assert est["p0_theta"] == 0.75
    assert est["output"]["format"] == "none"

    robot = cfg["robot"]
    assert robot["wheel_radius"] == 0.04
    assert robot["track_width"] == 0.35
    assert robot["counts_per_revolution"] == 600.0

    enc = cfg["sensors"]["encoders"]
    assert enc["enabled"] is False
    assert enc["period"] == 0.05
    assert enc["output"]["format"] == "none"

    assert cfg["metrics"]["format"] == "none"


def test_r_stays_absent_when_not_given():
    # No r flags at all: neither key may exist ("unset" means "derive R from
    # the GPS noise covariance").
    cfg = run_experiment.build_effective_config(make_args(estimator="on"))
    est = cfg["estimator"]
    assert "r_x" not in est
    assert "r_y" not in est

    # Only r_x given: the runner must not fabricate r_y in the saved config.
    cfg = run_experiment.build_effective_config(
        make_args(estimator="on", estimator_r_x=0.15))
    est = cfg["estimator"]
    assert est["r_x"] == 0.15
    assert "r_y" not in est