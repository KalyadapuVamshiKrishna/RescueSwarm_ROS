# Troubleshooting

Check here first when something breaks. Add every new fix (newest first in its
section). Format: symptom → cause → fix → when seen.

First moves for any problem:
1. `bash .claude/skills/rescueswarm-sim/scripts/check_env.sh`
2. `bash .claude/skills/rescueswarm-sim/scripts/cleanup.sh` (add `--yes` to stop leftovers)
3. In the failing terminal: `echo $ROS_DISTRO $GZ_VERSION $VIRTUAL_ENV`

## Python / venv

### `AttributeError: _ARRAY_API not found` or a crash importing `cv_bridge`
- **Cause:** NumPy 2 is installed in the environment, but the apt `cv_bridge`
  was compiled against NumPy 1.x. This is what broke the old `ai_node`.
- **Fix:** use the project venv with `numpy<2`:
  `source .venv/bin/activate && pip install "numpy<2"`; check with
  `python -c "import numpy; print(numpy.__version__)"`.
- **Seen:** old setup (from the spec), before Phase 0.

## Processes and ports

### SITL or Gazebo says the port is in use / second drone won't connect
- **Cause:** a previous run left `gz sim`, `arducopter` or MAVROS running and
  holding ports 5760/5770 or 9002/9012.
- **Fix:** `bash .claude/skills/rescueswarm-sim/scripts/cleanup.sh --yes`
- **Seen:** expected; add the real date when it first happens.

## Gazebo

## ArduPilot SITL

## MAVROS

## Build (colcon, waf)
