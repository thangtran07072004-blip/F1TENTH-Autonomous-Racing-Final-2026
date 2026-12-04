#!/usr/bin/env python3
"""Simulation-only: Ego overtaking, opponents obstacle avoidance only."""
import os
import signal
import subprocess
import time
from datetime import datetime
from pathlib import Path

PARAMS = {
    "straight_speed": 5.0,  # proven baseline; V67_SPEED releases above it
    "v67_corner_target": 10.0,
    "v68_lateral_accel": 7.5,
    "turning_speed": 2.5,
    "medium_turn_speed": 1.8,
    "sharp_turn_speed": 1.2,
    "guard_horizon": 8.0,
    "guard_braking": 2.0,
    "speed_acceleration": 3.0,
    "map_guard_anticipation": 2.0,
    "map_guard_avoid_speed": 0.75,
    "adaptive_avoid_max_speed": 1.2,
    "gap_recovery_speed": 0.45,
    "gap_recovery_clearance": 0.55,
    "lateral_extra_margin": 0.10,
    "lateral_prediction_horizon": 1.5,
    "lateral_adjust_speed": 1.2,
    "corner_assist_max_speed": 1.2,
}

def main():
    exe = Path(os.environ["EXE"])
    if not exe.is_file() or not os.access(exe, os.X_OK):
        raise SystemExit("Missing executable")
    root = Path.home() / "F1Tenth-Repository/multi_agent/controller_logs"
    log_dir = root / ("python_trial_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    log_dir.mkdir(parents=True)
    ego_cap = float(os.environ.get("V68_MAX_SPEED", "15.0"))
    if not 5.0 <= ego_cap <= 15.0:
        raise SystemExit("V68_MAX_SPEED must be between 5 and 15")
    processes = []
    print("ROLE TEST | PHASE 1 |", log_dir, flush=True)
    try:
        for name in ("ego", "robot1", "robot2", "robot3"):
            ego = name == "ego"
            args = [str(exe), "--ros-args", "-r", "__node:=gap_follow_" + name]
            if not ego:
                for src, dst in (("/scan", f"/{name}/scan"), ("/drive", f"/{name}/drive"), ("/ego_racecar/odom", f"/{name}/odom")):
                    args += ["-r", src + ":=" + dst]
            params = dict(PARAMS, role_speed_limit=ego_cap if ego else 0.6)
            for key, val in params.items():
                args += ["-p", f"{key}:={val}"]
            args += ["-p", "overtaking_enabled:=" + ("true" if ego else "false")]
            with (log_dir / (name + ".log")).open("w") as log:
                p = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(p)
            print(f"{name}: overtaking={ego} cap={params['role_speed_limit']} pid={p.pid}", flush=True)
            time.sleep(0.5)
        while all(p.poll() is None for p in processes):
            time.sleep(0.2)
        raise RuntimeError("A controller exited; stopping all controllers. See logs.")
    except KeyboardInterrupt:
        print("Stopping controllers.", flush=True)
    finally:
        for p in processes:
            if p.poll() is None:
                try: os.killpg(p.pid, signal.SIGINT)
                except ProcessLookupError: pass
        for p in processes:
            try: p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()

if __name__ == "__main__": main()
