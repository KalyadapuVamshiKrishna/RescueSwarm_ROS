#!/usr/bin/env python3
"""Start one or two generated drones in Gazebo with ArduPilot SITL (no ROS).

1. Regenerates the model, flat world and params from config/ (gen_model,
   gen_params), so what flies is always what the YAML says.
2. Starts `gz sim` (server only with -s, unless --gui) on generated/worlds/flat_<drone>.sdf,
   or, with --scenario, on that scenario's world (tools/gen_world.py) with the
   drone standing on the launch grid (written to <out>/world.sdf).
3. Starts SITL in JSON mode: it talks to the model's ArduPilotPlugin on the
   drone's Gazebo JSON port and serves MAVLink on its TCP port (config/sim.yaml).

    python tools/sim_gazebo.py --drone drone1 [--gui] [--scenario config/scenarios/base_rect.yaml]
    python tools/sim_gazebo.py --drone drone1 --drone drone2 --scenario config/scenarios/base_rect.yaml
                                                           # Ctrl-C stops everything
    Two drones need a scenario: they stand at opposite corners of the launch grid
    (mission.yaml launch.corner_inset_m), one SITL each (ports in config/sim.yaml).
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
from fsutil import gen_lock


def scenario_world(drones, scenario: Path, out: Path):
    """Scenario world + these drones on their launch-grid spots -> out/world.sdf.
    drones: a name or a list of 1-2 names. Returns (world path, truth dict with a
    "drones" entry added)."""
    drones = [drones] if isinstance(drones, str) else list(drones)
    mission = yaml.safe_load(open(ROOT / "config/mission.yaml"))
    wdir, truth, _ = gen_world.generate(scenario)
    d = Drone()
    spots = gen_world.drone_spawns(truth, drones, d.footprint_radius, mission["launch"]["corner_inset_m"])
    yaw = math.radians(float(d.cfg["sim_model"]["model_spawn_yaw_deg"]))
    z = gen_model.spawn_height(d)
    text = (wdir / "world.sdf").read_text()
    truth["drones"] = {}
    for drone in drones:
        spot, model = spots[drone], f"rs_quad_{drone}"
        text = gen_world.add_drones(text, [(model, spot[0], spot[1], z, yaw)])
        # The drone's kits, held under it by its detachable joints (Phase 5).
        text = text.replace("  </world>", gen_model.kit_includes(model, d.payload, spot[0], spot[1], z, yaw) + "\n  </world>")
        truth["drones"][drone] = {"x": spot[0], "y": spot[1], "z": z, "yaw_rad": yaw}
    (out / "world.sdf").write_text(text)
    (out / "truth.json").write_text(json.dumps(truth, indent=1))
    return out / "world.sdf", truth


def start(drone, out: Path, gui: bool = False, scenario: Path = None):
    """Generate, then launch gz sim + one SITL per drone. drone: a name or a list of
    names. Returns [(name, Popen)]; logs in out/ (gz_sim.log, sitl.log; with several
    drones sitl_<drone>.log and a SITL folder out/sitl_<drone> each, because every
    instance writes its own eeprom and logs). With a scenario, out/world.sdf and
    out/truth.json describe the run; several drones need one."""
    drones = [drone] if isinstance(drone, str) else list(drone)
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    origin = yaml.safe_load(open(ROOT / "config/mission.yaml"))["origin"]
    ap = ROOT / sim["ardupilot"]["dir"]
    if len(drones) > 1 and not scenario:
        raise ValueError("several drones need a scenario (they stand on its launch grid)")
    out.mkdir(parents=True, exist_ok=True)
    # Port block (env RS_PORT_BLOCK, runner/run_scenario.py): several runs at once each use
    # their own SITL instances / ports and their own model + params folders. 0 = manual work.
    from rs_bringup import project
    block = project.port_block()
    ports = {dn: project.drone(dn) for dn in drones}
    models_dir = ROOT / "generated" / ("models" if block == 0 else f"models_b{block}")
    params_dir = ROOT / "generated" / ("params" if block == 0 else f"params_b{block}")
    gen = {}
    with gen_lock(ROOT):          # other runs may be generating at the same time
        for dn in drones:
            _, world = gen_model.generate(dn, models_dir=models_dir, json_port=ports[dn]["gazebo_json_port"])
            gen[dn] = gen_params.generate(dn, out_dir=params_dir)
        if scenario:
            world, _ = scenario_world(drones, Path(scenario), out)

    env = dict(os.environ)
    env["RS_PROJECT_ROOT"] = str(ROOT)  # lets cleanup.sh recognise our processes
    env["GZ_VERSION"] = "harmonic"
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = os.path.expanduser(sim["ardupilot_gazebo"]["plugin_dir"])
    # This run's drone models first, then the shared ones (people, kit).
    env["GZ_SIM_RESOURCE_PATH"] = ":".join(dict.fromkeys([str(models_dir), str(ROOT / "generated" / "models")]))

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
    for dn in drones:
      d = ports[dn]
      air, simparm, _ = gen[dn]
      tag = "" if len(drones) == 1 else f"_{dn}"
      (out / f"sitl{tag}").mkdir(exist_ok=True)
      own = air.parent / f"rs_{dn}.parm"           # per-aircraft safety params (RTL height = its layer)
      defaults = ",".join(str(p) for p in (ap / "Tools/autotest/default_params/copter.parm", air, own, simparm))
      launch(f"sitl{tag}", [str(ap / "build/sitl/bin/arducopter"), "--model", "JSON", "--speedup", "1", "--slave", "0",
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
                    "-I", str(d["sitl_instance"])], out / f"sitl{tag}")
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
    ap.add_argument("--drone", action="append", help="name from config/sim.yaml; repeat for two drones (default drone1)")
    ap.add_argument("--gui", action="store_true", help="also open the Gazebo window")
    ap.add_argument("--scenario", type=Path, help="scenario YAML: its world, drone on the launch grid")
    args = ap.parse_args()
    names = args.drone or ["drone1"]
    out = ROOT / "results" / "manual" / time.strftime(f"gazebo_{'_'.join(names)}_%Y%m%d_%H%M%S")
    procs = start(names, out, args.gui, args.scenario)
    from rs_bringup import project
    ports = {n: project.drone(n) for n in names}
    print(f"Gazebo + SITL running for {', '.join(names)}. MAVLink: "
          + ", ".join(f"{n} tcp:127.0.0.1:{ports[n]['mavlink_tcp_port']}" for n in names) + f". Logs: {out}\nCtrl-C to stop.")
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
