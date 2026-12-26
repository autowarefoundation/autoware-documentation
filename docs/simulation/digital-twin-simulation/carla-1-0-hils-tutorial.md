# CARLA 1.0 with HILS

This page runs Autoware in a closed loop on [CARLA 1.0](https://github.com/carla-simulator/carla/releases/tag/1.0) as a hardware-in-the-loop simulation (HILS). Autoware receives no ROS topic from the simulator. A bridge sends what the sensors, the camera, and the CAN bus of a real vehicle send. Autoware decodes the sensor data with the drivers that it uses on a vehicle, and it drives through the vehicle stack of a car with an AutonomouStuff PACMod drive-by-wire unit.

The bridge is `scenario-hils` of [`autoware_carla_scenario`](https://github.com/autowarefoundation/autoware_carla_scenario). It writes the packets and the camera images with [`hilspy`](https://github.com/autowarefoundation/hilspy). The launch file, the bridge configuration, and the simulated PACMod unit are in [`autoware_carla_interface_v2`](https://github.com/autowarefoundation/autoware_carla_interface_v2).

{{ diagram("images/carla-1-0-hils.svg", "The bridge turns CARLA's measurements into packets and camera images, and Autoware's drivers decode them. The control command returns through the PACMod vehicle stack and the CAN bus.") }}

| Path    | The bridge sends                                                        | Autoware decodes it with                                                                                | Topic                                     |
| ------- | ----------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------- | ----------------------------------------- |
| LiDAR   | Hesai Pandar XT32 packets, UDP port 2368, 10 Hz                         | `nebula_hesai`                                                                                          | `/sensing/lidar/top/pointcloud_raw_ex`    |
| GNSS    | Septentrio Binary Format (SBF), TCP port 28784, 10 Hz                   | `septentrio_gnss_driver`                                                                                | `/sensing/gnss/ublox/nav_sat_fix`         |
| IMU     | Tamagawa Seiki CAN frames `0x319` and `0x31A`, `vcan0`, 100 Hz          | `ros2_socketcan` and `tamagawa_imu_driver`                                                              | `/sensing/imu/tamagawa/imu_raw`           |
| Camera  | 1920 × 1080 images, the V4L2 device `/dev/video10`, 10 Hz               | `v4l2_camera`                                                                                           | `/sensing/camera/traffic_light/image_raw` |
| Vehicle | `VehicleState` and `PowerMode` CAN frames (`hils_vehicle.dbc`), `vcan0` | `hils_pacmod_ecu`, then PACMod CAN frames to `pacmod3` and `pacmod_interface`                           | `/vehicle/status/*`                       |
| Control | (receives `ActuatorCmd` CAN frames: throttle, brake, and steering)      | `raw_vehicle_cmd_converter`, `pacmod_interface`, `pacmod3`, then PACMod CAN frames to `hils_pacmod_ecu` | `/control/command/control_cmd`            |

The virtual CAN interface `vcan0`, the virtual camera `/dev/video10` of [v4l2loopback](https://github.com/umlaeute/v4l2loopback), and the loopback network take the place of the cables, so one computer is enough. The dev container uses the network of the host (`network_mode: host`), so `127.0.0.1` and `vcan0` are the same in the container and on the host. There is no ROS 2 communication between the bridge and Autoware.

The LiDAR, the GNSS receiver, the IMU, and the camera use the drivers of real products, and the vehicle uses the open vehicle stack of a car with a PACMod: `pacmod3`, `pacmod_interface`, and `raw_vehicle_cmd_converter`. Only the PACMod unit itself is simulated. `hils_pacmod_ecu` speaks PACMod to Autoware on `vcan0`, and it drives the pedals and the steering of the CARLA vehicle through the bridge. It obeys commands only while it is enabled and they arrive, it shifts only at standstill with the brake on, and it limits the rate of the steering wheel. `hils_vehicle_interface` only switches Autoware on and off with the ignition, and it initializes the localization, sets the route, and engages.

`raw_vehicle_cmd_converter` turns the acceleration into throttle and brake with the pedal maps of CARLA's `vehicle.lincoln.mkz`, which were measured on a straight of `Town10HD_Opt` (`config/hils/mkz_accel_map.csv` and `mkz_brake_map.csv`).

Autoware runs on the wall clock (`use_sim_time` is `false`), so the simulation must run at real time.

!!! note "Tested versions"

    This procedure was tested on 2026-12-26, on an existing workspace of Autoware, not on a fresh clone. The PACMod packages and `autoware_carla_interface_v2` were built in a fresh overlay workspace.

    - Autoware: the `main` branch of every repository (`repositories/autoware.repos` with `repositories/autoware-nightly.repos` on top; Autoware Universe at `6287bd8002`)
    - Dev container image: `ghcr.io/autowarefoundation/autoware:universe-devel-cuda-jazzy` (built 2026-12-17)
    - `autoware_carla_interface_v2`: the `main` branch (commit `e0b85bf`), with the versions of its `pacmod.repos`
    - `autoware_carla_scenario`: 36.7.15 on the host, with typesafe-carla 1.6.0. In the dev container, `rosdep install` had installed 36.7.14, the release before
    - `hilspy`: 0.19.5, the published wheels, on the host and in the dev container
    - CARLA: the CARLA 1.0 release package (commit `3ea166118`)

## Set up Autoware, CARLA, and the map

Follow the [CARLA 1.0 tutorial](carla-1-0-tutorial.md) up to and including [Set up autoware_carla_scenario and CARLA](carla-1-0-tutorial.md#set-up-autoware_carla_scenario-and-carla), with these differences:

- Check out `autoware_carla_scenario` v36.7.15 instead of the version on that page, and run `uv sync` again.
- You do not need the Docker launcher of `autoware_carla_scenario`. On this page, Autoware is a process that you start yourself, as on a vehicle.

`autoware_carla_interface_v2` depends on the drivers, so that page already installs them: `aw-index-cli` adds `tamagawa_imu_driver` to the workspace, `rosdep install` installs `septentrio_gnss_driver` and `v4l2_camera`, and `nebula_hesai` and `ros2_socketcan` are part of Autoware.

## Add the PACMod vehicle stack

In the dev container, add the PACMod packages to the workspace, install their dependencies, and build them:

```bash
cd ~/autoware
vcs import src < src/index/autoware_carla_interface_v2/autoware_carla_interface_v2/pacmod.repos
rosdep install -y --from-paths src --ignore-src --rosdistro $ROS_DISTRO --as-root pip:false
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --packages-up-to pacmod3 pacmod_interface ros2_socketcan autoware_carla_interface_v2
```

`pacmod.repos` adds `pacmod3`, `pacmod3_msgs`, and `pacmod_interface`. It also raises `ros2_socketcan` to 1.4.0: the sender of the version that Autoware pins turns the loopback of its CAN socket off, so `hils_pacmod_ecu` on the same computer does not receive the commands of `pacmod3`.

The vehicle interfaces of `autoware_carla_interface_v2` read and write the CAN bus with [`hilspy`](https://github.com/autowarefoundation/hilspy). `autoware_carla_interface_v2` depends on `autoware_carla_scenario` through the pip key `python3-autoware-carla-scenario-pip`, so `rosdep install` installs it, and with it the version of `hilspy` that the bridge requires. As in the [CARLA 1.0 tutorial](carla-1-0-tutorial.md), `--as-root pip:false` makes rosdep run `pip` as the `aw` user, which installs into `~/.local`.

On the host, the `uv sync` of `autoware_carla_scenario` installs the same version of `hilspy` for the bridge. Its published wheels write the camera images, so no build from source is necessary.

## Create the virtual CAN interface and the camera

On the host, let `scenario-hils` create `vcan0` and `/dev/video10` from the bridge configuration. It runs the Ansible playbooks of `hilspy` and asks for your `sudo` password. It installs v4l2loopback, and it adds you to the `video` group. A systemd service and a configuration of v4l2loopback create both devices again at every boot.

```bash
HILS_CONFIG=~/autoware/src/index/autoware_carla_interface_v2/autoware_carla_interface_v2/config/hils/scenario-hils-pacmod.yaml
uvx --from 'autoware-carla-scenario[hils-setup]==36.7.15' scenario-hils $HILS_CONFIG --setup
```

Log out and in again, so that you are in the `video` group, or start the bridge with `sg video -c '...'`.

Check on the host, and in the dev container, that the interface is up:

```console
$ ip -br link show vcan0
vcan0            UNKNOWN        <NOARP,UP,LOWER_UP>
```

Check on the host that the camera exists:

```console
$ ls -l /dev/video10
crw-rw----+ 1 root video 81, 0 ... /dev/video10
```

The dev container must see `/dev/video10`. A privileged container sees it. If yours does not, add the device to the Compose file of the container (`devices: ["/dev/video10:/dev/video10"]`) and start the container again.

## Georeference the map

The GNSS driver gives latitude and longitude, but the map of `Town10HD_Opt` has only local coordinates. In the dev container, write a copy of the map in the projection of the CARLA level:

```bash
source ~/autoware/install/setup.bash
ros2 run autoware_carla_interface_v2 hils_geo_map \
  ~/autoware_data/maps/autoware_maps/Town10HD_Opt \
  ~/autoware_data/maps/hils/Town10HD_Opt
```

The level places its local coordinates at latitude 0 and longitude 0, so the vehicle appears in the Atlantic Ocean. The command also removes duplicate points from the lane boundaries, which make the intersection module of the planner crash. The point cloud map is a link to the original, so keep both directories.

```text
.../hils/Town10HD_Opt: 9477 lanelet2 nodes georeferenced (+proj=tmerc +lat_0=0 +lon_0=0 ...), 18 duplicate points dropped
```

## Run the simulation

Use four terminals. CARLA, the bridge, and Autoware keep running between scenarios.

1. On the host, start CARLA. It does not need `--ros2`, because the bridge gets its data through the CARLA client. It must render, because the camera needs images, so do not add `-nullrhi`.

   ```bash
   cd ~/.autoware_carla_scenario/bin/carla
   ./CarlaUnreal.sh -RenderOffScreen -nosound
   ```

2. On the host, start the bridge:

   ```bash
   cd ~/autoware_carla_scenario
   HILS_CONFIG=~/autoware/src/index/autoware_carla_interface_v2/autoware_carla_interface_v2/config/hils/scenario-hils-pacmod.yaml
   uv run scenario-hils $HILS_CONFIG
   ```

   ```text
   vehicle_can: can://vcan0 (dbc:.../hils_vehicle.dbc)
   imu_can: can://vcan0 (dbc:.../tamagawa_imu.dbc)
   gnss: tcp://127.0.0.1:28784?listen (sbf)
   lidar_top: udp://127.0.0.1:2368 (lidar:pandar_xt32)
   ...
   ready: waiting for scenarios (ego 'Ego')
   ```

   **Warning:** The configuration makes the bridge listen on port 7700 of every network interface, without authentication. On a shared network, set `runner.listen` in the configuration to `127.0.0.1:7700`.

3. In the dev container, start Autoware with the PACMod vehicle stack, the camera, the georeferenced map, and the goal of the drive:

   ```bash
   source ~/autoware/install/setup.bash
   ros2 launch autoware_carla_interface_v2 autoware_hils.launch.xml \
     vehicle_interface:=pacmod camera_device:=/dev/video10 \
     map_path:=$HOME/autoware_data/maps/hils/Town10HD_Opt \
     goal_set:=true goal_x:=-107.57 goal_y:=-78.58 goal_yaw:=1.5924
   ```

   The first processes can take more than 40 seconds to appear. Wait until the start is complete, about 100 seconds after the command. Until a scenario runs, the drivers report timeouts, because the vehicle is off. Add `rviz:=true` to open RViz.

   With `camera_device`, `v4l2_camera` reads the images of the bridge, and the traffic light recognition of Autoware finds the lights in them with its fine detector, as on a car. Without a camera, add `launch_traffic_light_module:=false`, so that Autoware ignores the traffic lights.

4. On the host, run a scenario. This is the right turn of the [CARLA 1.0 tutorial](carla-1-0-tutorial.md#run-a-sample-scenario), from lanelet 3235 into lanelet 1281:

   ```bash
   cd ~/autoware_carla_scenario
   uv run scenario \
     scenario=intersection_passing/right_turn map=town10hd_opt \
     ego.entity=hils hils.ready_timeout_s=300 \
     ego.vehicle_type=vehicle.lincoln.mkz ego.initial_speed_kmh=0.0 \
     ego.spawn_lanelet_id=3235 ego.spawn_s=7.0 \
     'scenario.expected_route_lanelet_ids=[4766,1281]' \
     ego.goal_lanelet_id=1281 ego.goal_s=70.0 \
     scenario.timeout_seconds=120 server.max_tick_rate_hz=20
   ```

   | Setting                                | Why                                                                                                                                                       |
   | -------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------- |
   | `ego.entity=hils`                      | The commands that the bridge receives drive the ego vehicle                                                                                               |
   | `ego.initial_speed_kmh=0.0`            | Autoware engages at standstill. The scenario's own value of 20 km/h pushes the vehicle at the moment of the start, and it left the lane and hit an object |
   | `server.max_tick_rate_hz=20`           | Runs the simulation at real time, which the wall clock of Autoware needs                                                                                  |
   | `ego.vehicle_type=vehicle.lincoln.mkz` | The vehicle of the pedal maps, and of the steering ratio that `pacmod_interface` assumes                                                                  |

   The goal of the drive is the one that you gave to Autoware in step 3. The bridge does not send it.

## What happens in a run

1. The scenario spawns the vehicle, and the bridge switches the ignition on with the `PowerMode` frame.
2. `hils_vehicle_interface` answers `Ready`, and the bridge starts the sensors and the camera.
3. Autoware initializes its localization from the GNSS position and finds the heading by NDT matching. Then `hils_vehicle_interface` sets the route and engages autonomous mode, and `pacmod_interface` enables the simulated PACMod unit.
4. The clock of the scenario starts, and Autoware drives. If the traffic light is red, Autoware stops at the stop line, and it goes on when the light turns green. The scenario passes when the vehicle reaches the road after the turn.
5. The bridge switches the ignition off, and Autoware stops and clears the route.

The Autoware log shows these steps:

```text
[hils_pacmod_ecu]: Simulated PACMod on can://vcan0
[hils_vehicle_interface]: Ignition on: starting Autoware
[hils_vehicle_interface]: Autoware awake: EcuStatus.Ready = 1
[hils_vehicle_interface]: localization initialize accepted
[hils_vehicle_interface]: route set accepted
[hils_vehicle_interface]: change to autonomous accepted
[hils_vehicle_interface]: Autoware engaged
```

The scenario prints the result:

```text
[IntersectionPassingScenario] Result: PASSED — Entity 'Ego' is on road '5' (any lane) (s=0.15, t=-1.19) at 19.00s (19.00s)
```

To run the scenario again, repeat step 4 only.

While the vehicle drives, check in the dev container that the data comes from the drivers:

```bash
ros2 topic info -v /sensing/lidar/top/pointcloud_raw_ex | grep 'Node name'
ros2 topic hz /sensing/camera/traffic_light/image_raw
ros2 topic echo --once --qos-durability transient_local /api/fail_safe/mrm_state
```

In the test, the topics had these publishers, and these rates while the scenario ran:

| Topic                                     | Publisher                | Rate   |
| ----------------------------------------- | ------------------------ | ------ |
| `/sensing/lidar/top/pointcloud_raw_ex`    | `hesai_ros_wrapper_node` | 9 Hz   |
| `/sensing/gnss/ublox/nav_sat_fix`         | `septentrio_gnss_driver` | 10 Hz  |
| `/sensing/imu/tamagawa/imu_raw`           | `tag_can_driver`         | 100 Hz |
| `/sensing/camera/traffic_light/image_raw` | `v4l2_camera`            | 9 Hz   |
| `/vehicle/status/velocity_status`         | `pacmod_interface`       | 50 Hz  |
| `/control/command/control_cmd`            | `control_command_gate`   | 33 Hz  |

The scenario passed in three runs in a row, each time after 19 seconds. The vehicle drove 60 m at up to 4.5 m/s. The light was green when the vehicle arrived, and Autoware recognized it as green, so the vehicle did not stop. For more than 99% of each drive, the position of Autoware was within 10 cm of the path that the vehicle drove in CARLA. The last second of each run is not counted, because the logs of Autoware and of CARLA end at different times. `mrm_state` stayed `NORMAL` (`state: 1`).

The simulation must run at real time, so the computer must not be busy with other work. In a run while other processes kept the CPU busy (a load average of about 37 on 16 cores), the LiDAR driver published at 8 Hz, NDT scan matching fell below its score threshold, and Autoware stopped the vehicle with a minimal risk maneuver.

This video shows a run on 2026-12-23, with the previous versions, in which the light was red when the vehicle arrived. The vehicle stood at the stop line for 6 seconds, and it started 0.7 seconds after Autoware recognized green:

[![Hardware-in-the-loop simulation demo with Autoware x CARLA](https://img.youtube.com/vi/IpmhgmGcadE/maxresdefault.jpg)](https://youtu.be/IpmhgmGcadE)

## Troubleshooting

| Symptom                                                                                                                   | Cause and fix                                                                                                                                |
| ------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------- |
| The bridge stops with `the sbf codec does not take the option(s) epoch`, or because the `v4l2` transport is not available | `hilspy` is older than 0.19.5. Check out the version of `autoware_carla_scenario` in the tested versions, and run `uv sync` again            |
| `rosdep install` fails with `Could not find an activated virtualenv (required)`                                           | `--as-root pip:false` is missing, so rosdep runs the system `pip` with `sudo`. Add the option                                                |
| The bridge cannot open `/dev/video10` (permission denied)                                                                 | You are not in the `video` group yet. Log out and in again, or start the bridge with `sg video -c '...'`                                     |
| `v4l2_camera` fails to start its stream                                                                                   | The camera has no image yet. Start the bridge before Autoware                                                                                |
| The bridge stops with `Address already in use`                                                                            | Another bridge still runs. Stop it first                                                                                                     |
| `Error receiving CAN message: vcan0 - CAN Receive Timeout` in the Autoware log                                            | No scenario runs, so nothing sends IMU frames. This is normal between scenarios                                                              |
| `localization initialize rejected (The vehicle is not stopped.)` in the Autoware log, at the start of another run         | The speed of the last run is still in Autoware's filter. `hils_vehicle_interface` tries again, and no action is necessary                    |
| The vehicle does not move after Autoware engages                                                                          | `hils_pacmod_ecu` does not receive the commands of `pacmod3`. Check that `pacmod.repos` raised `ros2_socketcan` to 1.4.0, and build it again |
| The vehicle starts at speed and leaves the lane                                                                           | `ego.initial_speed_kmh=0.0` is missing                                                                                                       |
| `/sensing/...` topics have no publisher, or `vcan0` is not found in the container                                         | The container does not use `network_mode: host`. The Compose files of Autoware set it                                                        |
| `Score is below the threshold` of `ndt_scan_matcher` in the Autoware log, and the vehicle stops on the way                | The simulation does not keep up with real time. Stop other processes that keep the CPU or the GPU busy, and run the scenario again           |

<!-- cspell:ignore hils hilspy vcan pacmod nullrhi -->
