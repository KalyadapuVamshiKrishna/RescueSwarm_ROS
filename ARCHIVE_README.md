# drone_ws archives

Archived 2026-12-04 from the lab PC, then deleted locally to free disk space.
Each folder is one snapshot, kept side by side because they are not a clean
version history:

| Folder | Came from | Date |
|---|---|---|
| `drone_ws_1st_zip_2026-04-21/` | `~/drone_ws_1st.zip` | 2026-04-21 |
| `drone_ws_complete_2026-04-22/` | `~/drone_ws_complete/drone_ws` | 2026-04-22 |
| `drone_ws_complete_2_zip_2026-04-22/` | `~/drone_ws_complete (2).zip` | 2026-04-22 |
| `drone_ws_2026-09-19/` | `~/drone_ws` | 2026-09-19 |

Left out: `build/`, `install/`, `log/` (colcon regenerates them).

Third-party packages cloned into `src/` of `drone_ws` and the first zip
(unmodified apart from an empty `COLCON_IGNORE` file in PX4-SITL_gazebo-classic,
which stopped colcon building it):

| Folder | Source | Commit |
|---|---|---|
| `src/PX4-SITL_gazebo-classic` | https://github.com/PX4/PX4-SITL_gazebo-classic.git | `f835e077d06eaf09a57d5152fcfb85244b53b77a` |
| `src/px4_msgs` | https://github.com/PX4/px4_msgs.git | `72fcfaa2750306c9fde8e30e14b5a6d67eb3264f` |
