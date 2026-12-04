#!/usr/bin/env bash
# Download the Gazebo Fuel people models listed in config/sim.yaml (people_models)
# into the project's fuel cache (third_party/fuel, gitignored). Safe to re-run.
#   source env.sh && bash tools/fetch_assets.sh
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
export GZ_FUEL_CACHE_PATH="$ROOT/$(python3 -c "import yaml;print(yaml.safe_load(open('$ROOT/config/sim.yaml'))['people_models']['fuel_cache'])")"
mkdir -p "$GZ_FUEL_CACHE_PATH"
python3 - "$ROOT" <<'PY' | while IFS='|' read -r owner name; do
import sys, yaml
pm = yaml.safe_load(open(sys.argv[1] + "/config/sim.yaml"))["people_models"]
for pose, m in pm.items():
    if isinstance(m, dict):
        print(f"{m['owner']}|{m['name']}")
PY
  echo "fetching $owner / $name"
  gz fuel download -u "https://fuel.gazebosim.org/1.0/$owner/models/$name"
done
du -sh "$GZ_FUEL_CACHE_PATH"
