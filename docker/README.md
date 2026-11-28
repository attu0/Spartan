# Spartan Docker (Arduino UNO Q)

Docker setup for running the Spartan ROS 2 Jazzy workspace (`spartan_bringup`, `spartan_depth_cam`,
`spartan_description`) on the Arduino UNO Q (arm64). Modeled on the Benzene setup, but headless:
no Gazebo, RViz, Nav2 or X11.

| File | Purpose |
|---|---|
| `Dockerfile` | ROS 2 Jazzy base + camera/serial deps, copies `python/src/spartan`, builds it |
| `build.sh` | Builds `spartan:latest`, creates `~/spartan/shared/ros2` |
| `docker-compose.yml` | Runs the container (host network, privileged, `/dev` mounted) |
| `workspace.sh` | Build-time `rosdep install` + `colcon build --symlink-install` |
| `entrypoint.sh` | Sets `ROS_DOMAIN_ID`, sources ROS and the workspace |
| `bash_aliases.txt` | `spartan_stereo`, `build_ros2_ws` |

## Layout

Put the `docker/` folder and `.dockerignore` at the repo root:

```
Spartan/
├── .dockerignore
├── docker/
└── python/src/spartan/{spartan_bringup,spartan_depth_cam,spartan_description,spartan_gazebo}
```

## Build and run (on the UNO Q)

```bash
cd ~/Spartan/docker
./build.sh
docker compose up -d
docker exec -it spartan bash
spartan_stereo
```

Build on a PC instead: `PLATFORM=linux/arm64 ./build.sh`, then `docker save spartan:latest | ssh <uno-q> docker load`.

## Notes

- Hardware: USB stereo camera (`/dev/video*`) and the Mega (`/dev/ttyACM*`) are visible via `privileged` + `/dev`.
- RViz/Gazebo: run on your PC with the same `ROS_DOMAIN_ID` (`~/spartan/shared/ros2/ros_domain_id.txt` on the UNO Q).
- Sim: `./build.sh --build-arg WITH_SIM=1` keeps `spartan_gazebo` (very heavy for the UNO Q).
- Source is copied at build time; uncomment the volume in `docker-compose.yml` for live edits, then `build_ros2_ws`.
- `main.py` / `app.yaml` (App Lab) are not in the image and keep running outside Docker.
