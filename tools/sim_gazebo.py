#!/usr/bin/env python3
"""Start one generated drone in Gazebo with ArduPilot SITL (no ROS).

1. Regenerates the model, flat world and params from config/ (gen_model,
   gen_params), so what flies is always what the YAML says.
2. Starts `gz sim` (server only with -s, unless --gui) on generated/worlds/flat_<drone>.sdf.
3. Starts SITL in JSON mode: it talks to the model's ArduPilotPlugin on the
   drone's Gazebo JSON port and serves MAVLink on its TCP port (config/sim.yaml).

    python tools/sim_gazebo.py --drone drone1 [--gui]     # Ctrl-C stops both
    then e.g.  mavproxy.py --master tcp:127.0.0.1:5760

Other tools import start()/stop() (the Phase 2 acceptance test does).
"""
import argparse
import os
import signal
import subprocess
import time
from pathlib import Path

import yaml

import gen_model
import gen_params
from drone_model import ROOT


def start(drone: str, out: Path, gui: bool = False):
    """Generate, then launch gz sim + SITL. Returns [(name, Popen)]; logs in out/."""
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    d = sim["drones"][drone]
    ap = ROOT / sim["ardupilot"]["dir"]
    _, world = gen_model.generate(drone)
    air, simparm, _ = gen_params.generate(drone)
    out.mkdir(parents=True, exist_ok=True)
    (out / "sitl").mkdir(exist_ok=True)

    env = dict(os.environ)
    env["RS_PROJECT_ROOT"] = str(ROOT)  # lets cleanup.sh recognise our processes
    env["GZ_VERSION"] = "harmonic"
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = os.path.expanduser(sim["ardupilot_gazebo"]["plugin_dir"])
    env["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "generated" / "models")

    procs = []

    def launch(name, cmd, cwd):
        p = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=open(out / f"{name}.log", "w"),
                             stderr=subprocess.STDOUT, start_new_session=True)
        procs.append((name, p))

    gz = ["gz", "sim", "-r", "-v", "3", str(world)]
    if not gui:
        gz.insert(2, "-s")
    launch("gz_sim", gz, ROOT)
    time.sleep(3)  # let Gazebo load the world before SITL starts sending
    defaults = ",".join(str(p) for p in (ap / "Tools/autotest/default_params/copter.parm", air, simparm))
    launch("sitl", [str(ap / "build/sitl/bin/arducopter"), "--model", "JSON", "--speedup", "1", "--slave", "0",
                    "--defaults", defaults, "--sysid", str(d["sysid"]), "--sim-address=127.0.0.1",
                    # SITL's default SERIAL0 is "tcp:0:wait": it blocks at boot until a
                    # client connects to the MAVROS port. "tcp:0" = same port, no wait,
                    # so tools on gcs_tcp_port (SERIAL1) work with or without MAVROS.
                    "--serial0", "tcp:0",
                    "-I", str(d["sitl_instance"])], out / "sitl")
    return procs


def stop(procs):
    for name, p in reversed(procs):
        for sig in (signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(p.pid, sig)
                p.wait(timeout=10)
                break
            except (ProcessLookupError, subprocess.TimeoutExpired):
                continue


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--drone", default="drone1")
    ap.add_argument("--gui", action="store_true", help="also open the Gazebo window")
    args = ap.parse_args()
    out = ROOT / "results" / "manual" / time.strftime(f"gazebo_{args.drone}_%Y%m%d_%H%M%S")
    procs = start(args.drone, out, args.gui)
    port = yaml.safe_load(open(ROOT / "config/sim.yaml"))["drones"][args.drone]["mavlink_tcp_port"]
    print(f"Gazebo + SITL running for {args.drone}. MAVLink: tcp:127.0.0.1:{port}. Logs: {out}\nCtrl-C to stop.")
    try:
        while all(p.poll() is None for _, p in procs):
            time.sleep(1)
        print("a process exited: " + ", ".join(n for n, p in procs if p.poll() is not None))
    except KeyboardInterrupt:
        pass
    finally:
        stop(procs)


if __name__ == "__main__":
    main()
