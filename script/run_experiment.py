#!/usr/bin/env python3
"""Run the robot simulator and save outputs to a timestamped directory.

Each invocation creates a directory named with the current timestamp under
``runs/`` (configurable via ``--runs-dir``). The simulator's trajectory CSV,
GPS observation CSV, encoder observation CSV, and (when the estimator is
enabled) estimate CSV and metrics CSV are written into that directory,
together with a log of the command and its output. The effective
configuration (base config file merged with CLI overrides) is always saved
as ``config.json`` for reproducibility.
"""
from __future__ import annotations

import argparse
import copy
import json
import subprocess
import sys
from datetime import datetime
from pathlib import Path

# Default configuration matching the C++ simulator defaults.
DEFAULT_CONFIG: dict = {
    "simulator": {
        "v": 1.0,
        "w": 0.2,
        "dt": 0.01,
        "duration": 10.0,
        "seed": 42,
        "integrator": "exact",
        "initial_state": {"x": 0.0, "y": 0.0, "theta": 0.0},
    },
    "output": {
        "format": "csv",
        "path": "output.csv",
    },
    "metrics": {
        "format": "csv",
        "path": "metrics.csv",
    },
    "process_noise": {
        "enabled": False,
        "sigma_x": 0.1,
        "sigma_y": 0.1,
        "sigma_theta": 0.1,
    },
    "robot": {
        "wheel_radius": 0.05,
        "track_width": 0.30,
        "counts_per_revolution": 500,
    },
    "sensors": {
        "gps": {
            "enabled": True,
            "period": 0.1,
            "noise": {
                "enabled": True,
                "types": ["gaussian"],
                "sigma": 0.1,
                "range": 0.2,
                "spike_probability": 0.05,
                "spike_sigma": 1.0,
            },
            "output": {
                "format": "csv",
                "path": "gps.csv",
            },
        },
        "encoders": {
            "enabled": True,
            "period": 0.02,
            "output": {
                "format": "csv",
                "path": "encoders.csv",
            },
        },
    },
    "estimator": {
        "enabled": False,
        "type": "ekf",
        "integrator": "rk4",
        "q_x": 0.1,
        "q_y": 0.1,
        "q_theta": 0.1,
        "p0_x": 1.0,
        "p0_y": 1.0,
        "p0_theta": 0.5,
        # r_x / r_y are intentionally absent: "unset" means "derive R from
        # the GPS noise covariance", so they must not be written explicitly.
        "output": {
            "format": "csv",
            "path": "estimate.csv",
        },
    },
}


def find_binary() -> Path:
    """Locate the simulator binary relative to the repository root."""
    repo_root = Path(__file__).resolve().parent.parent
    candidates = [
        repo_root / "build" / "debug" / "source" / "robot_simulator_state_estimation",
        repo_root / "build" / "release" / "source" / "robot_simulator_state_estimation",
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate
    raise FileNotFoundError(
        "Simulator binary not found. Build with:\n"
        "  cmake --preset debug && cmake --build --preset debug --parallel"
    )


def deep_merge(base: dict, override: dict) -> dict:
    """Recursively merge *override* into a copy of *base*."""
    result = copy.deepcopy(base)
    for key, value in override.items():
        if key in result and isinstance(result[key], dict) and isinstance(value, dict):
            result[key] = deep_merge(result[key], value)
        else:
            result[key] = value
    return result


def prune_inactive_noise_params(config: dict) -> dict:
    """Drop GPS noise parameters whose type is not listed in ``types``.

    The C++ parser treats the presence of a JSON key as an explicit
    specification and rejects a parameter whose noise type is missing from
    ``types`` (``check_noise_param_consistency``). A saved config that still
    carries inactive defaults (e.g. ``range`` under ``types: ["gaussian"]``)
    would therefore fail on re-run. The noise model only builds the
    components listed in ``types``, so removing inactive parameters does not
    change behavior. Returns a copy; the input is left untouched.
    """
    result = copy.deepcopy(config)
    noise = result.get("sensors", {}).get("gps", {}).get("noise")
    if not isinstance(noise, dict):
        return result
    # A missing ``types`` key means the C++ default ["gaussian"] applies.
    types = noise.get("types", ["gaussian"])
    required_type = {"sigma": "gaussian", "range": "uniform",
                     "spike_probability": "spike", "spike_sigma": "spike"}
    for param, needed in required_type.items():
        if param in noise and needed not in types:
            del noise[param]
    return result


def build_effective_config(args: argparse.Namespace) -> dict:
    """Build the effective config: defaults ← base file ← CLI overrides."""
    # Start from defaults, then overlay the base config file if provided.
    config = copy.deepcopy(DEFAULT_CONFIG)
    if args.config:
        config_path = Path(args.config)
        if config_path.exists():
            with open(config_path) as f:
                base = json.load(f)
            config = deep_merge(config, base)
        else:
            print(f"Warning: config file not found: {args.config}", file=sys.stderr)

    # Apply CLI overrides.
    sim = config.setdefault("simulator", {})
    if args.v is not None:
        sim["v"] = args.v
    if args.w is not None:
        sim["w"] = args.w
    if args.dt is not None:
        sim["dt"] = args.dt
    if args.duration is not None:
        sim["duration"] = args.duration
    if args.seed is not None:
        sim["seed"] = args.seed
    if args.simulator_integrator is not None:
        sim["integrator"] = args.simulator_integrator
    init = sim.setdefault("initial_state", {})
    if args.initial_x is not None:
        init["x"] = args.initial_x
    if args.initial_y is not None:
        init["y"] = args.initial_y
    if args.initial_theta is not None:
        init["theta"] = args.initial_theta

    out = config.setdefault("output", {})
    if args.out is not None:
        out["format"] = args.out

    pn = config.setdefault("process_noise", {})
    if args.process_noise is not None:
        pn["enabled"] = args.process_noise == "on"
    if args.process_noise_sigma_x is not None:
        pn["sigma_x"] = args.process_noise_sigma_x
    if args.process_noise_sigma_y is not None:
        pn["sigma_y"] = args.process_noise_sigma_y
    if args.process_noise_sigma_theta is not None:
        pn["sigma_theta"] = args.process_noise_sigma_theta

    gps = config.setdefault("sensors", {}).setdefault("gps", {})
    if args.gps is not None:
        gps["enabled"] = args.gps == "on"
    if args.gps_period is not None:
        gps["period"] = args.gps_period
    noise = gps.setdefault("noise", {})
    if args.gps_noise is not None:
        noise["enabled"] = args.gps_noise == "on"
    if args.gps_noise_type:
        noise["types"] = args.gps_noise_type.split("+")
    if args.gps_noise_sigma is not None:
        noise["sigma"] = args.gps_noise_sigma
    if args.gps_noise_range is not None:
        noise["range"] = args.gps_noise_range
    if args.gps_noise_spike_probability is not None:
        noise["spike_probability"] = args.gps_noise_spike_probability
    if args.gps_noise_spike_sigma is not None:
        noise["spike_sigma"] = args.gps_noise_spike_sigma
    gps_out = gps.setdefault("output", {})
    if args.gps_out is not None:
        gps_out["format"] = args.gps_out

    robot = config.setdefault("robot", {})
    if args.robot_wheel_radius is not None:
        robot["wheel_radius"] = args.robot_wheel_radius
    if args.robot_track_width is not None:
        robot["track_width"] = args.robot_track_width
    if args.robot_counts_per_revolution is not None:
        robot["counts_per_revolution"] = args.robot_counts_per_revolution

    encoders = config.setdefault("sensors", {}).setdefault("encoders", {})
    if args.encoders is not None:
        encoders["enabled"] = args.encoders == "on"
    if args.encoders_period is not None:
        encoders["period"] = args.encoders_period
    enc_out = encoders.setdefault("output", {})
    if args.encoders_out is not None:
        enc_out["format"] = args.encoders_out

    est = config.setdefault("estimator", {})
    if args.estimator is not None:
        est["enabled"] = args.estimator == "on"
    if args.estimator_type is not None:
        est["type"] = args.estimator_type
    if args.estimator_integrator is not None:
        est["integrator"] = args.estimator_integrator
    if args.estimator_q_x is not None:
        est["q_x"] = args.estimator_q_x
    if args.estimator_q_y is not None:
        est["q_y"] = args.estimator_q_y
    if args.estimator_q_theta is not None:
        est["q_theta"] = args.estimator_q_theta
    # r_x / r_y are only written when given: "unset" means "derive R from the
    # GPS noise covariance", so the key must stay absent otherwise.
    if args.estimator_r_x is not None:
        est["r_x"] = args.estimator_r_x
    if args.estimator_r_y is not None:
        est["r_y"] = args.estimator_r_y
    if args.estimator_p0_x is not None:
        est["p0_x"] = args.estimator_p0_x
    if args.estimator_p0_y is not None:
        est["p0_y"] = args.estimator_p0_y
    if args.estimator_p0_theta is not None:
        est["p0_theta"] = args.estimator_p0_theta
    est_out = est.setdefault("output", {})
    if args.estimator_out is not None:
        est_out["format"] = args.estimator_out

    metrics = config.setdefault("metrics", {})
    if args.metrics_out is not None:
        metrics["format"] = args.metrics_out

    # Drop parameters whose type is not listed, so the saved config can be
    # re-run through the C++ parser (which checks key presence vs. types).
    return prune_inactive_noise_params(config)


def build_command(binary: Path, args: argparse.Namespace, run_dir: Path) -> list[str]:
    """Construct the simulator command line, forcing CSV output into *run_dir*."""
    cmd = [str(binary)]
    if args.config:
        cmd.extend(["--config", args.config])
    if args.v is not None:
        cmd.extend(["--v", str(args.v)])
    if args.w is not None:
        cmd.extend(["--w", str(args.w)])
    if args.dt is not None:
        cmd.extend(["--dt", str(args.dt)])
    if args.duration is not None:
        cmd.extend(["--duration", str(args.duration)])
    if args.seed is not None:
        cmd.extend(["--seed", str(args.seed)])
    if args.simulator_integrator is not None:
        cmd.extend(["--simulator-integrator", args.simulator_integrator])
    if args.initial_x is not None:
        cmd.extend(["--initial-x", str(args.initial_x)])
    if args.initial_y is not None:
        cmd.extend(["--initial-y", str(args.initial_y)])
    if args.initial_theta is not None:
        cmd.extend(["--initial-theta", str(args.initial_theta)])
    if args.gps:
        cmd.extend(["--gps", args.gps])
    if args.gps_period is not None:
        cmd.extend(["--gps-period", str(args.gps_period)])
    if args.gps_noise:
        cmd.extend(["--gps-noise", args.gps_noise])
    if args.gps_noise_type:
        cmd.extend(["--gps-noise-type", args.gps_noise_type])
    if args.gps_noise_sigma is not None:
        cmd.extend(["--gps-noise-sigma", str(args.gps_noise_sigma)])
    if args.gps_noise_range is not None:
        cmd.extend(["--gps-noise-range", str(args.gps_noise_range)])
    if args.out is not None:
        cmd.extend(["--out", args.out])
    if args.process_noise is not None:
        cmd.extend(["--process-noise", args.process_noise])
    if args.process_noise_sigma_x is not None:
        cmd.extend(["--process-noise-sigma-x", str(args.process_noise_sigma_x)])
    if args.process_noise_sigma_y is not None:
        cmd.extend(["--process-noise-sigma-y", str(args.process_noise_sigma_y)])
    if args.process_noise_sigma_theta is not None:
        cmd.extend(["--process-noise-sigma-theta", str(args.process_noise_sigma_theta)])
    if args.gps_noise_spike_probability is not None:
        cmd.extend(["--gps-noise-spike-probability", str(args.gps_noise_spike_probability)])
    if args.gps_noise_spike_sigma is not None:
        cmd.extend(["--gps-noise-spike-sigma", str(args.gps_noise_spike_sigma)])
    if args.gps_out is not None:
        cmd.extend(["--gps-out", args.gps_out])
    if args.robot_wheel_radius is not None:
        cmd.extend(["--robot-wheel-radius", str(args.robot_wheel_radius)])
    if args.robot_track_width is not None:
        cmd.extend(["--robot-track-width", str(args.robot_track_width)])
    if args.robot_counts_per_revolution is not None:
        cmd.extend(["--robot-counts-per-revolution",
                    str(args.robot_counts_per_revolution)])
    if args.encoders is not None:
        cmd.extend(["--encoders", args.encoders])
    if args.encoders_period is not None:
        cmd.extend(["--encoders-period", str(args.encoders_period)])
    if args.encoders_out is not None:
        cmd.extend(["--encoders-out", args.encoders_out])
    if args.estimator is not None:
        cmd.extend(["--estimator", args.estimator])
    if args.estimator_type is not None:
        cmd.extend(["--estimator-type", args.estimator_type])
    if args.estimator_integrator is not None:
        cmd.extend(["--estimator-integrator", args.estimator_integrator])
    if args.estimator_q_x is not None:
        cmd.extend(["--estimator-q-x", str(args.estimator_q_x)])
    if args.estimator_q_y is not None:
        cmd.extend(["--estimator-q-y", str(args.estimator_q_y)])
    if args.estimator_q_theta is not None:
        cmd.extend(["--estimator-q-theta", str(args.estimator_q_theta)])
    if args.estimator_r_x is not None:
        cmd.extend(["--estimator-r-x", str(args.estimator_r_x)])
    if args.estimator_r_y is not None:
        cmd.extend(["--estimator-r-y", str(args.estimator_r_y)])
    if args.estimator_p0_x is not None:
        cmd.extend(["--estimator-p0-x", str(args.estimator_p0_x)])
    if args.estimator_p0_y is not None:
        cmd.extend(["--estimator-p0-y", str(args.estimator_p0_y)])
    if args.estimator_p0_theta is not None:
        cmd.extend(["--estimator-p0-theta", str(args.estimator_p0_theta)])
    if args.estimator_out is not None:
        cmd.extend(["--estimator-out", args.estimator_out])
    if args.metrics_out is not None:
        cmd.extend(["--metrics-out", args.metrics_out])
    # Force CSV output into the run directory (overrides config file values).
    cmd.extend(["--output", str(run_dir / "output.csv")])
    cmd.extend(["--gps-output", str(run_dir / "gps.csv")])
    # Encoder output path is not a runner flag; force it like the ones above
    # (harmless when the encoder is disabled).
    cmd.extend(["--encoders-output", str(run_dir / "encoders.csv")])
    # The estimator output path is not a runner flag; force it like the ones
    # above (harmless when the estimator is disabled).
    cmd.extend(["--estimator-output", str(run_dir / "estimate.csv")])
    # Same for the metrics output path (harmless when the estimator is
    # disabled: no metrics are computed then).
    cmd.extend(["--metrics-output", str(run_dir / "metrics.csv")])
    return cmd


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description="Run the robot simulator and save outputs to a timestamped directory.",
    )
    parser.add_argument("--config", help="Path to experiment config JSON")
    parser.add_argument("--v", type=float, help="Linear velocity [m/s]")
    parser.add_argument("--w", type=float, help="Angular velocity [rad/s]")
    parser.add_argument("--dt", type=float, help="Time step [s]")
    parser.add_argument("--duration", type=float, help="Simulation time [s]")
    parser.add_argument("--seed", type=int, help="Random seed")
    parser.add_argument("--simulator-integrator", choices=["euler", "rk4", "exact"],
                        help="True-trajectory integrator")
    parser.add_argument("--initial-x", type=float, help="Initial x [m]")
    parser.add_argument("--initial-y", type=float, help="Initial y [m]")
    parser.add_argument("--initial-theta", type=float, help="Initial theta [rad]")
    parser.add_argument("--out", choices=["csv", "none"], help="Write trajectory CSV")
    parser.add_argument("--process-noise", choices=["on", "off"],
                        help="Perturb the true trajectory with process noise")
    parser.add_argument("--process-noise-sigma-x", type=float,
                        help="Process noise spectral density for x [m/sqrt(s)]")
    parser.add_argument("--process-noise-sigma-y", type=float,
                        help="Process noise spectral density for y [m/sqrt(s)]")
    parser.add_argument("--process-noise-sigma-theta", type=float,
                        help="Process noise spectral density for theta [rad/sqrt(s)]")
    parser.add_argument("--gps", choices=["on", "off"], help="Simulate GPS sensor")
    parser.add_argument("--gps-period", type=float, help="GPS sampling period [s]")
    parser.add_argument("--gps-noise", choices=["on", "off"], help="Add GPS noise")
    parser.add_argument(
        "--gps-noise-type",
        help="Noise types joined by '+' (gaussian, uniform, spike)",
    )
    parser.add_argument("--gps-noise-sigma", type=float, help="Gaussian std [m]")
    parser.add_argument("--gps-noise-range", type=float, help="Uniform half-width [m]")
    parser.add_argument("--gps-noise-spike-probability", type=float,
                        help="Spike probability")
    parser.add_argument("--gps-noise-spike-sigma", type=float, help="Spike std [m]")
    parser.add_argument("--gps-out", choices=["csv", "none"], help="Write GPS CSV output")
    parser.add_argument("--robot-wheel-radius", type=float,
                        help="Wheel radius [m]")
    parser.add_argument("--robot-track-width", type=float,
                        help="Track width (distance between wheels) [m]")
    parser.add_argument("--robot-counts-per-revolution", type=float,
                        help="Encoder resolution [counts/rev]")
    parser.add_argument("--encoders", choices=["on", "off"],
                        help="Simulate wheel encoder sensor")
    parser.add_argument("--encoders-period", type=float,
                        help="Encoder sampling period [s]")
    parser.add_argument("--encoders-out", choices=["csv", "none"],
                        help="Write encoder CSV output")
    parser.add_argument("--estimator", choices=["on", "off"],
                        help="Run the state estimator")
    parser.add_argument("--estimator-type", choices=["ekf", "kf"],
                        help="Estimator type")
    parser.add_argument("--estimator-integrator", choices=["euler", "rk4", "exact"],
                        help="Filter integrator")
    parser.add_argument("--estimator-q-x", type=float,
                        help="Estimator process noise spectral density for x [m/sqrt(s)]")
    parser.add_argument("--estimator-q-y", type=float,
                        help="Estimator process noise spectral density for y [m/sqrt(s)]")
    parser.add_argument("--estimator-q-theta", type=float,
                        help="Estimator process noise spectral density for theta [rad/sqrt(s)]")
    parser.add_argument("--estimator-r-x", type=float,
                        help="Observation std for x [m] (default: GPS noise covariance)")
    parser.add_argument("--estimator-r-y", type=float,
                        help="Observation std for y [m] (default: GPS noise covariance)")
    parser.add_argument("--estimator-p0-x", type=float,
                        help="Initial estimate std for x [m]")
    parser.add_argument("--estimator-p0-y", type=float,
                        help="Initial estimate std for y [m]")
    parser.add_argument("--estimator-p0-theta", type=float,
                        help="Initial estimate std for theta [rad]")
    parser.add_argument("--estimator-out", choices=["csv", "none"],
                        help="Write estimate CSV output")
    parser.add_argument("--metrics-out", choices=["csv", "none"],
                        help="Write metrics CSV output")
    parser.add_argument(
        "--runs-dir",
        default=None,
        help="Directory for run outputs (default: <repo_root>/runs)",
    )
    args = parser.parse_args(argv)

    # Resolve runs directory (default: repository root).
    if args.runs_dir:
        runs_dir = Path(args.runs_dir)
    else:
        runs_dir = Path(__file__).resolve().parent.parent / "runs"

    # Create timestamped run directory.
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = runs_dir / timestamp
    if run_dir.exists():
        print(f"Error: directory already exists: {run_dir}", file=sys.stderr)
        return 1
    run_dir.mkdir(parents=True)

    # Locate the simulator binary.
    try:
        binary = find_binary()
    except FileNotFoundError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1

    # Build and save the effective config (defaults ← base file ← CLI overrides).
    effective_config = build_effective_config(args)
    config_path = run_dir / "config.json"
    with open(config_path, "w") as f:
        json.dump(effective_config, f, indent=2)
        f.write("\n")

    # Run the simulator.
    cmd = build_command(binary, args, run_dir)
    result = subprocess.run(cmd, capture_output=True, text=True)

    # Write log.
    log_path = run_dir / "run.log"
    with open(log_path, "w") as f:
        f.write(f"Command: {' '.join(cmd)}\n")
        f.write(f"Exit code: {result.returncode}\n")
        f.write(f"\n--- stdout ---\n{result.stdout}")
        if result.stderr:
            f.write(f"\n--- stderr ---\n{result.stderr}")

    if result.returncode != 0:
        print(
            f"Error: simulator failed (exit code {result.returncode})",
            file=sys.stderr,
        )
        if result.stderr:
            print(result.stderr, file=sys.stderr)
        return result.returncode

    print(f"Run saved to {run_dir}")
    if result.stdout:
        print(result.stdout, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())