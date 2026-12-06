#!/usr/bin/env python3
"""Start one generated drone in Gazebo with ArduPilot SITL (no ROS).

1. Regenerates the model, flat world and params from config/ (gen_model,
   gen_params), so what flies is always what the YAML says.
2. Starts `gz sim` (server only with -s, unless --gui) on generated/worlds/flat_<drone>.sdf,
   or, with --scenario, on that scenario's world (tools/gen_world.py) with the
   drone standing on the launch grid (written to <out>/world.sdf).
3. Starts SITL in JSON mode: it talks to the model's ArduPilotPlugin on the
   drone's Gazebo JSON port and serves MAVLink on its TCP port (config/sim.yaml).

    python tools/sim_gazebo.py --drone drone1 [--gui] [--scenario config/scenarios/base_rect.yaml]
                                                           # Ctrl-C stops both
    then e.g.  mavproxy.py --master tcp:127.0.0.1:5762   (SITL SERIAL1; 5760 is MAVROS's)

Other tools import start()/stop() (the Phase 2 acceptance test does).
"""
import argparse
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import yaml

import gen_model
import gen_params
import gen_world
from drone_model import ROOT, Drone


def scenario_world(drone: str, scenario: Path, out: Path):
    """Scenario world + this drone on its launch-grid spot -> out/world.sdf.
    Returns (world path, truth dict with a "drones" entry added)."""
    mission = yaml.safe_load(open(ROOT / "config/mission.yaml"))
    wdir, truth, _ = gen_world.generate(scenario)
    spot = gen_world.drone_spawns(truth, [drone], mission["launch"]["drone_spacing_fraction"])[drone]
    d = Drone()
    yaw = math.radians(float(d.cfg["sim_model"]["model_spawn_yaw_deg"]))
    z = gen_model.spawn_height(d)
    model = f"rs_quad_{drone}"
    text = gen_world.add_drones((wdir / "world.sdf").read_text(), [(model, spot[0], spot[1], z, yaw)])
    # The drone's kits, held under it by its detachable joints (Phase 5).
    text = text.replace("  </world>", gen_model.kit_includes(model, d.payload, spot[0], spot[1], z, yaw) + "\n  </world>")
    (out / "world.sdf").write_text(text)
    truth["drones"] = {drone: {"x": spot[0], "y": spot[1], "z": z, "yaw_rad": yaw}}
    (out / "truth.json").write_text(json.dumps(truth, indent=1))
    return out / "world.sdf", truth


def start(drone: str, out: Path, gui: bool = False, scenario: Path = None):
    """Generate, then launch gz sim + SITL. Returns [(name, Popen)]; logs in out/.
    With a scenario, out/world.sdf and out/truth.json describe the run."""
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    origin = yaml.safe_load(open(ROOT / "config/mission.yaml"))["origin"]
    d = sim["drones"][drone]
    ap = ROOT / sim["ardupilot"]["dir"]
    _, world = gen_model.generate(drone)
    air, simparm, _ = gen_params.generate(drone)
    out.mkdir(parents=True, exist_ok=True)
    (out / "sitl").mkdir(exist_ok=True)
    if scenario:
        world, _ = scenario_world(drone, Path(scenario), out)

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
        gz[2:2] = ["-s", "--headless-rendering"]  # cameras render without a window (EGL)
    launch("gz_sim", gz, ROOT)
    time.sleep(3)  # let Gazebo load the world before SITL starts sending
    defaults = ",".join(str(p) for p in (ap / "Tools/autotest/default_params/copter.parm", air, simparm))
    launch("sitl", [str(ap / "build/sitl/bin/arducopter"), "--model", "JSON", "--speedup", "1", "--slave", "0",
                    "--defaults", defaults, "--sysid", str(d["sysid"]), "--sim-address=127.0.0.1",
                    # SITL's default SERIAL0 is "tcp:0:wait": it blocks at boot until a
                    # client connects to the MAVROS port. "tcp:0" = same port, no wait,
                    # so tools on gcs_tcp_port (SERIAL1) work with or without MAVROS.
                    "--serial0", "tcp:0",
                    # SITL location = home + the position the Gazebo plugin sends, which is
                    # measured from the Gazebo world origin. So home = the world origin
                    # (mission.yaml), and a drone spawned on the grid reports the grid's
                    # lat/lon. Heading is unused with Gazebo (attitude comes from it).
                    "--home", f"{origin['lat_deg']},{origin['lon_deg']},{origin['alt_m']},0",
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
    ap.add_argument("--scenario", type=Path, help="scenario YAML: its world, drone on the launch grid")
    args = ap.parse_args()
    out = ROOT / "results" / "manual" / time.strftime(f"gazebo_{args.drone}_%Y%m%d_%H%M%S")
    procs = start(args.drone, out, args.gui, args.scenario)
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
