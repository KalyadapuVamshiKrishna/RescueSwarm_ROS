# nidar_ws archive

Archived 2026-12-04 from `~/nidar_ws` on the lab PC (folder dated 2026-09-23), then
deleted locally to free disk space.

Left out: `build/`, `install/`, `log/` (colcon regenerates them with `colcon build`).

Third-party packages that were cloned into `src/` (unmodified, so not copied here).
Restore them with:

| Folder | Source | Commit |
|---|---|---|
| `src/ros_gz` | https://github.com/gazebosim/ros_gz.git | `28e586a3d41f80f4a91e81902b8618c9d506022c` (0.244.26+1) |
| `src/mavros` | https://github.com/mavlink/mavros.git | `22ae5b7cc7cdb4cb9c2070a8213c72dae445a23e` (tag 2.15.1) |

    cd src
    git clone https://github.com/gazebosim/ros_gz.git && git -C ros_gz checkout 28e586a3d41f80f4a91e81902b8618c9d506022c
    git clone https://github.com/mavlink/mavros.git && git -C mavros checkout 2.15.1
