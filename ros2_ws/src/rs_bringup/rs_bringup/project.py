"""Find the project folder and read its config/*.yaml (the single source of truth).

Launch files call these helpers so no port, namespace or path is hard-coded.
The project root comes from RS_PROJECT_ROOT, which env.sh exports.
"""
import os
from pathlib import Path

import yaml


def root() -> Path:
    r = os.environ.get("RS_PROJECT_ROOT")
    if not r:
        raise RuntimeError("RS_PROJECT_ROOT is not set: run `source ~/rescueswarm_sim/env.sh` first")
    return Path(r)


def load(name: str) -> dict:
    """Load config/<name>.yaml, e.g. load('sim') or load('tests/phase1')."""
    with open(root() / "config" / f"{name}.yaml") as f:
        return yaml.safe_load(f)


def drone(name: str) -> dict:
    sim = load("sim")
    if name not in sim["drones"]:
        raise KeyError(f"{name} not in config/sim.yaml (have: {', '.join(sim['drones'])})")
    return sim["drones"][name]


def ardupilot_dir() -> Path:
    return root() / load("sim")["ardupilot"]["dir"]
