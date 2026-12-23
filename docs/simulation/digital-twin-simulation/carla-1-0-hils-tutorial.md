# CARLA 1.0 with HILS

This page runs Autoware in a closed loop on [CARLA 1.0](https://github.com/carla-simulator/carla/releases/tag/1.0) as a hardware-in-the-loop simulation (HILS). Autoware receives no ROS topic from the simulator. A bridge sends what the sensors and the CAN bus of a real vehicle send, and Autoware decodes the sensor data with the drivers that it uses on a vehicle.

The bridge is `scenario-hils` of [`autoware_carla_scenario`](https://github.com/autowarefoundation/autoware_carla_scenario). It writes the packets with [`hilspy`](https://github.com/autowarefoundation/hilspy). The launch file and the bridge configuration are in [`autoware_carla_interface_v2`](https://github.com/autowarefoundation/autoware_carla_interface_v2).

{{ diagram("images/carla-1-0-hils.svg", "The bridge turns CARLA's measurements into packets, and Autoware's drivers decode them. The control command returns over the CAN bus.") }}

| Path    | The bridge sends                                               | Autoware decodes it with                                  | Topic                                  |
| ------- | -------------------------------------------------------------- | --------------------------------------------------------- | -------------------------------------- |
| LiDAR   | Hesai Pandar XT32 packets, UDP port 2368, 10 Hz                | `nebula_hesai`                                            | `/sensing/lidar/top/pointcloud_raw_ex` |
| GNSS    | Septentrio Binary Format (SBF), TCP port 28784, 10 Hz          | `septentrio_gnss_driver`                                  | `/sensing/gnss/ublox/nav_sat_fix`      |
| IMU     | Tamagawa Seiki CAN frames `0x319` and `0x31A`, `vcan0`, 100 Hz | `ros2_socketcan` and `tamagawa_imu_driver`                | `/sensing/imu/tamagawa/imu_raw`        |
| Vehicle | `VehicleStatus` and `PowerMode` CAN frames, `vcan0`            | `hils_vehicle_interface` of `autoware_carla_interface_v2` | `/vehicle/status/*`                    |
| Control | (receives `ControlCmd` CAN frames, 50 Hz)                      | `hils_vehicle_interface` of `autoware_carla_interface_v2` | `/control/command/control_cmd`         |

The virtual CAN interface `vcan0` and the loopback network take the place of the cables, so one computer is enough. The dev container uses the network of the host (`network_mode: host`), so `127.0.0.1` and `vcan0` are the same in the container and on the host. There is no ROS 2 communication between the bridge and Autoware.

The LiDAR, the GNSS receiver, and the IMU use the drivers of real products. The vehicle interface does not: `hils_vehicle_interface` and its CAN messages (`config/hils/carla_autoware.dbc`) exist for this simulation. On a vehicle, the interface of that vehicle takes its place.

Autoware runs on the wall clock (`use_sim_time` is `false`), so the simulation must run at real time.

!!! note "Tested versions"

    This procedure was tested on 2026-12-23, on an existing workspace that was updated to these versions and rebuilt, not on a fresh clone. `autoware_carla_scenario` was a fresh clone. `vcan0` was created with the playbook of `hilspy` through its own script, not with `scenario-hils --setup`.

    - Autoware: the `main` branch of every repository (`repositories/autoware.repos` with `repositories/autoware-nightly.repos` on top; Autoware Universe at `6287bd8002`)
    - Dev container image: `ghcr.io/autowarefoundation/autoware:universe-devel-cuda-jazzy` (built 2026-12-17)
    - `autoware_carla_interface_v2`: the `main` branch (commit `cd6ce14`)
    - `autoware_carla_scenario`: 36.3.34, with typesafe-carla 1.6.0
    - `hilspy`: 0.19.1
    - CARLA: the CARLA 1.0 release package (commit `3ea166118`)

## Set up Autoware, CARLA, and the map

Follow the [CARLA 1.0 tutorial](carla-1-0-tutorial.md) up to and including [Set up autoware_carla_scenario and CARLA](carla-1-0-tutorial.md#set-up-autoware_carla_scenario-and-carla), with these differences:

- Check out `autoware_carla_scenario` v36.3.34 instead of the version on that page, and run `uv sync` again.
- You do not need the Docker launcher of `autoware_carla_scenario`. On this page, Autoware is a process that you start yourself, as on a vehicle.

`autoware_carla_interface_v2` depends on the drivers, so that page already installs them: `aw-index-cli` adds `tamagawa_imu_driver` to the workspace, `rosdep install` installs `septentrio_gnss_driver`, and `nebula_hesai` and `ros2_socketcan` are part of Autoware.

## Install hilspy

The bridge and `hils_vehicle_interface` both use `hilspy`, version 0.19 or later. With 0.18, the bridge cannot send the GNSS data.

- On the host, the lock file of `autoware_carla_scenario` v36.3.34 installs `hilspy` 0.19.1 with `uv sync`.
- In the dev container, install the same version for Autoware:

  ```bash
  pip install hilspy==0.19.1
  ```

## Create the virtual CAN interface

On the host, let `scenario-hils` create `vcan0` from the bridge configuration. It runs the Ansible playbook of `hilspy` and asks for your `sudo` password. A systemd service creates the interface again at every boot.

```bash
HILS_CONFIG=~/autoware/src/index/autoware_carla_interface_v2/autoware_carla_interface_v2/config/hils/scenario-hils.yaml
uvx --from 'autoware-carla-scenario[hils-setup]==36.3.34' scenario-hils $HILS_CONFIG --setup
```

Alternatively, create it by hand until the next reboot:

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
```

Check on the host, and in the dev container, that the interface is up:

```console
$ ip -br link show vcan0
vcan0            UNKNOWN        <NOARP,UP,LOWER_UP>
```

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

1. On the host, start CARLA. It does not need `--ros2`, because the bridge gets its data through the CARLA client.

   ```bash
   cd ~/.autoware_carla_scenario/bin/carla
   ./CarlaUnreal.sh -RenderOffScreen -nosound
   ```

2. On the host, start the bridge:

   ```bash
   cd ~/autoware_carla_scenario
   HILS_CONFIG=~/autoware/src/index/autoware_carla_interface_v2/autoware_carla_interface_v2/config/hils/scenario-hils.yaml
   uv run scenario-hils $HILS_CONFIG
   ```

   ```text
   vehicle_can: can://vcan0 (dbc:.../carla_autoware.dbc)
   imu_can: can://vcan0 (dbc:.../tamagawa_imu.dbc)
   gnss: tcp://127.0.0.1:28784?listen (sbf)
   lidar_top: udp://127.0.0.1:2368 (lidar:pandar_xt32)
   connected to CARLA at localhost:2000
   ready: waiting for scenarios (ego 'Ego')
   ```

   **Warning:** The configuration makes the bridge listen on port 7700 of every network interface, without authentication. On a shared network, set `runner.listen` in the configuration to `127.0.0.1:7700`.

3. In the dev container, start Autoware with the georeferenced map and the goal of the drive:

   ```bash
   source ~/autoware/install/setup.bash
   ros2 launch autoware_carla_interface_v2 autoware_hils.launch.xml \
     map_path:=$HOME/autoware_data/maps/hils/Town10HD_Opt \
     goal_set:=true goal_x:=-107.57 goal_y:=-78.58 goal_yaw:=1.5924 \
     launch_traffic_light_module:=false
   ```

   The first processes can take more than 40 seconds to appear. Wait until the start is complete, about 100 seconds after the command. Until a scenario runs, the drivers report timeouts, because the vehicle is off.

   No camera is simulated, so Autoware does not see the traffic lights. With `launch_traffic_light_module:=false`, it ignores them. Without this argument, the vehicle stopped at the stop line for about 4 seconds and then went on, and the scenario passed after 37 seconds instead of 24. Add `rviz:=true` to open RViz.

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
   | `ego.vehicle_type=vehicle.lincoln.mkz` | The vehicle whose steering angle `hils_vehicle_interface` converts by default                                                                             |

   The goal of the drive is the one that you gave to Autoware in step 3. The bridge does not send it.

## What happens in a run

1. The scenario spawns the vehicle, and the bridge switches the ignition on with the `PowerMode` frame.
2. `hils_vehicle_interface` answers `Ready`, and the bridge starts the sensors.
3. Autoware initializes its localization from the GNSS position and finds the heading by NDT matching. Then `hils_vehicle_interface` sets the route and engages autonomous mode.
4. The clock of the scenario starts, and Autoware drives. The scenario passes when the vehicle reaches the road after the turn.
5. The bridge switches the ignition off, and Autoware stops and clears the route.

The Autoware log shows these steps:

```text
[hils_vehicle_interface]: Ignition on: starting Autoware
[hils_vehicle_interface]: Autoware awake: EcuStatus.Ready = 1
[hils_vehicle_interface]: localization initialize accepted
[hils_vehicle_interface]: route set accepted
[hils_vehicle_interface]: change to autonomous accepted
[hils_vehicle_interface]: Autoware engaged
```

The scenario prints the result:

```text
[IntersectionPassingScenario] Result: PASSED — Entity 'Ego' is on road '5' (any lane) (s=0.14, t=-1.18) at 23.85s (23.85s)
```

To run the scenario again, repeat step 4 only.

While the vehicle drives, check in the dev container that the data comes from the drivers:

```bash
ros2 topic info -v /sensing/lidar/top/pointcloud_raw_ex | grep 'Node name'
ros2 topic hz /sensing/lidar/top/pointcloud_raw_ex
ros2 topic echo --once --qos-durability transient_local /api/fail_safe/mrm_state
```

In the test, the topics had these publishers and rates:

| Topic                                  | Publisher                | Rate   |
| -------------------------------------- | ------------------------ | ------ |
| `/sensing/lidar/top/pointcloud_raw_ex` | `hesai_ros_wrapper_node` | 10 Hz  |
| `/sensing/gnss/ublox/nav_sat_fix`      | `septentrio_gnss_driver` | 10 Hz  |
| `/sensing/imu/tamagawa/imu_raw`        | `tag_can_driver`         | 100 Hz |
| `/vehicle/status/velocity_status`      | `hils_vehicle_interface` | 50 Hz  |
| `/control/command/control_cmd`         | `control_command_gate`   | 33 Hz  |

The vehicle drove 60 m at up to 4.4 m/s. The position of Autoware stayed within 3 cm of the driven path for 95% of the time, and `mrm_state` stayed `NORMAL` (`state: 1`).

This video shows a run of this procedure:

[![Hardware-in-the-loop simulation demo with Autoware x CARLA](https://img.youtube.com/vi/IpmhgmGcadE/maxresdefault.jpg)](https://youtu.be/IpmhgmGcadE)

## Troubleshooting

| Symptom                                                                                                           | Cause and fix                                                                                                                      |
| ----------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------- |
| The bridge stops with `the sbf codec does not take the option(s) epoch`                                           | `hilspy` is older than 0.19. Check out `autoware_carla_scenario` v36.3.34 and run `uv sync`. See [Install hilspy](#install-hilspy) |
| The bridge stops with `Address already in use`                                                                    | Another bridge still runs. Stop it first                                                                                           |
| `Error receiving CAN message: vcan0 - CAN Receive Timeout` in the Autoware log                                    | No scenario runs, so nothing sends IMU frames. This is normal between scenarios                                                    |
| `localization initialize rejected (The vehicle is not stopped.)` in the Autoware log, at the start of another run | The speed of the last run is still in Autoware's filter. `hils_vehicle_interface` tries again, and no action is necessary          |
| The vehicle starts at speed and leaves the lane                                                                   | `ego.initial_speed_kmh=0.0` is missing                                                                                             |
| `/sensing/...` topics have no publisher, or `vcan0` is not found in the container                                 | The container does not use `network_mode: host`. The Compose files of Autoware set it                                              |

<!-- cspell:ignore hils hilspy vcan -->
