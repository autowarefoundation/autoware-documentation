<!-- cspell:ignore addsitedir camfront cosmos cyclonedds dashcam DCUDA flashdreams ftheta gencode hyperion imageio latentdrive matplotlib moderngl mpire omegaconf onnx openmdw pycg pyquaternion rclpy roadgen rptw safetensors taehv termcolor trimesh venv webdataset yasm zenoh -->

# Rendering CARLA 1.0 sensors with carla_canvas

[`carla_canvas`](https://github.com/autowarefoundation/carla_canvas) takes some of CARLA's sensors over and has a renderer outside CARLA draw them. The sensors keep their place in the simulation: their poses and the scene come from CARLA, and the rendered data goes out on the sensors' ROS 2 topics, so Autoware runs as it does with CARLA's own sensors. The next simulation step waits until the rendered data of the current one is out (lockstep).

This page renders Autoware's front camera with [`cosmos-canvas`](https://github.com/autowarefoundation/cosmos-canvas), which generates it with NVIDIA's [Cosmos3-Nano-Sim-Auto](https://huggingface.co/nvidia/Cosmos3-Nano-Sim-Auto) world model. [LatentDrive](https://huggingface.co/AutowareFoundation/latent_drive), a camera-only end-to-end planner, drives the ego, so the drive follows what the rendered camera shows.

It builds on [CARLA 1.0 with autoware_carla_interface_v2](carla-1-0-tutorial.md). Follow that page first, and make sure that its sample scenario passes.

!!! warning "Work in progress"

    Many parts of this page are still a work in progress. It depends on changes that are not merged yet, and it will be rewritten once they are:

    - [autowarefoundation/autoware_latent_drive#7](https://github.com/autowarefoundation/autoware_latent_drive/pull/7) adds `autoware_latent_drive_bridge` and `autoware_launch.patch`. Until it is merged, the `git apply` step in [Set up the workspace](#set-up-the-workspace) fails, because the `main` branch does not have the patch.
    - The `latentdrive` planning setting is not in `autoware_launch` yet, so this page applies it as a patch. Once it is merged into `autoware_launch`, the patch step will be removed.

!!! note "Tested versions"

    This procedure was tested on 2026-12-21, with:

    - Machine: one NVIDIA RTX PRO 6000 Blackwell Max-Q (96 GB, driver 620.70.10), with Ubuntu 22.04 on the host. Autoware ran in the Jazzy dev container, started by the Docker launcher of `autoware_carla_scenario`
    - Autoware: `main` at `8cc36d2` (2026-12-17), `autoware_launch` `f89b0ec6` with the bridge's `autoware_launch.patch`
    - `autoware_carla_interface_v2`: `cd6ce14`
    - `autoware_carla_scenario`: 31.13.1, with `typesafe-carla` 0.15.1
    - CARLA: the CARLA 1.0 release (`3ea1661`), installed as on the CARLA 1.0 page
    - `carla-canvas`: 0.4.0
    - `cosmos-canvas`: `780883f`
    - Cosmos3-Nano-Sim-Auto: revision `c3fa137`, run with [FlashDreams](https://github.com/NVIDIA/flashdreams) `5b23817`
    - The renderer of the world model's control images: [NVIDIA/cosmos](https://github.com/NVIDIA/cosmos) `0f3f45a` (`skills/cosmos3-inference-simulation-auto/scripts/wsm`)
    - LatentDrive: v1.0.0, `autoware_latent_drive` `80581ca` with `autoware_latent_drive_bridge`

    It also passed on three NVIDIA H100 GPUs with Autoware `cf234ae`, `autoware_launch` `3cdf4d2`, and the `ue58-dev` nightly build of CARLA of 2026-12-15 (`364e65b`), after Autoware's CUDA packages were rebuilt for the H100 (see [Troubleshooting](#troubleshooting)).

    <!-- TODO: update the autoware_latent_drive line once autowarefoundation/autoware_latent_drive#7 and #8 are merged and released. -->

## How it works

{{ diagram("images/carla-1-0-carla-canvas-lockstep.svg", "The next tick starts only after the rendered camera has been published.") }}

`carla_canvas` has two parts:

- A plugin, which the programs that talk to CARLA load. It takes the sensors named in the `carla_canvas` configuration over from CARLA, sends the renderer the scene (the map once, then the poses of the actors and the sensors at each tick), and after each tick holds the program until the renderer has published the sensors. The other sensors stay CARLA's.
- A renderer service, `carla-canvas serve`. It runs the renderer named in the configuration and publishes what the renderer draws on the sensors' ROS 2 topics.

| Component                       | Runs on             | Role                                                                                                         |
| ------------------------------- | ------------------- | ------------------------------------------------------------------------------------------------------------ |
| CARLA 1.0 server                | Host                | Simulates the world. Publishes LiDAR, `/clock`, and the vehicle status, and applies Autoware's control       |
| `autoware_carla_scenario`       | Host (Python, `uv`) | Runs the scenario and ticks the world. Its `carla_canvas` plugin holds the next tick until the camera is out |
| `carla-canvas serve` (renderer) | Host (Python)       | Runs `cosmos-canvas` with Cosmos3-Nano-Sim-Auto and publishes the generated camera on ROS 2                  |
| Autoware                        | Jazzy dev container | Drives the ego. LatentDrive generates the trajectory candidates in place of the rule-based planner           |
| `autoware_carla_interface_v2`   | Jazzy dev container | Spawns the sensor kit. Its `carla_canvas` plugin hands the front camera to the renderer                      |
| `autoware_latent_drive`         | Jazzy dev container | `latentdrive_node` runs the model with TensorRT. `autoware_latent_drive_bridge` connects it to Autoware      |

How one tick goes:

1. `autoware_carla_scenario` ticks the world. CARLA advances one step and publishes LiDAR, `/clock`, and the vehicle status.
2. The runner's `carla_canvas` plugin sends the renderer the scene of that step and waits. The renderer draws the camera and publishes it on Autoware's topic.
3. The tick call returns, and the runner can start the next tick. LatentDrive plans from the camera, and Autoware's control drives the ego.

### The cosmos-canvas renderer

`carla_canvas` loads the renderer that its configuration names (`renderer.backend`): a 3D Gaussian Splatting renderer, a reference renderer, or one of your own. See [Renderers](https://github.com/autowarefoundation/carla_canvas#renderers) in the `carla_canvas` README. This page uses the Cosmos3-Nano-Sim-Auto renderer of `cosmos-canvas`:

- It draws the scene of each tick as the world model's control image: the lanes and road borders of CARLA's map, the boxes of the road users, and the traffic lights from Autoware's lanelet2 map in the states that the interface publishes.
- The world model generates the camera from the control images and a caption, 0.4 simulated seconds at a time.
- It generates only the world model's own cameras, so the CARLA camera must be one of them.

### The LatentDrive planner

In Autoware, LatentDrive is one trajectory generator, as the rule-based planner is one (see [Autoware Architecture 2.0](../../design/autoware-architecture-v2/index.md)). `autoware_latent_drive_bridge` publishes its plan as `autoware_internal_planning_msgs/CandidateTrajectories`. The trajectory modifier and the planning validator then turn the candidates into `/planning/trajectory`, as they do for the Diffusion Planner.

## Requirements

- Everything in [Requirements](carla-1-0-tutorial.md#requirements) of the CARLA 1.0 page
- An NVIDIA GPU with about 52 GiB of free memory, for CARLA, Autoware, and the world model together. On one RTX PRO 6000, CARLA used 13–15 GiB, Autoware with LatentDrive 3.4 GiB, and the world model 32 GiB: 50 GiB in all
- NVIDIA driver R580 or later (CUDA 13), for FlashDreams
- Disk space for the world model (30 GiB), the video tokenizer that FlashDreams downloads on its first run (3 GiB), and the renderer's Python environment. FlashDreams asks for 100 GB of free space or more

## Set up the workspace

Set up the workspace as in [Set up the workspace](carla-1-0-tutorial.md#set-up-the-workspace). Then add `autoware_latent_drive`, and apply its bridge's patch to `autoware_launch`:

```bash
cd ~/autoware/src
git clone https://github.com/autowarefoundation/autoware_latent_drive.git
cd ~/autoware/src/launcher/autoware_launch
git apply ~/autoware/src/autoware_latent_drive/ros2/autoware_latent_drive_bridge/autoware_launch.patch
```

`autoware_launch` selects the trajectory generator with `planning_setting`, which takes `rule_based` (the default) or `diffusion_planner`. The patch adds `latentdrive`. Without it, Autoware cannot run LatentDrive. `autoware_latent_drive` is outside the Autoware 2.0.0 release (see [Autonomous driving stack architecture](../../design/autoware-architecture-v2/roadmap/autonomous-driving-stack-architecture.md)).

## Build in the dev container

1. Build the workspace as in [Build in the dev container](carla-1-0-tutorial.md#build-in-the-dev-container).

2. Download LatentDrive's one-camera model on the host. The dev container has no `hf`, and the workspace is mounted in it.

   ```bash
   cd ~/autoware/src/autoware_latent_drive
   hf download AutowareFoundation/latent_drive --revision v1.0.0 \
     --include camfront-rptw-lane2-e1.onnx --local-dir models/onnx/latent_drive
   ```

3. Build its TensorRT engine in the dev container. An engine is specific to the GPU and the TensorRT version that it is built with.

   ```bash
   cd ~/autoware/src/autoware_latent_drive
   scripts/build.sh models/onnx/latent_drive/camfront-rptw-lane2-e1.onnx
   ```

   The engine is written to `models/engine/camfront-rptw-lane2-e1-mixed.engine`.

## Download the map

Download the map as in [Download the map](carla-1-0-tutorial.md#download-the-map).

## Set up cosmos-canvas

The renderer runs on the host, in a Python environment of its own on top of FlashDreams.

1. Download the world model. It is released under the [OpenMDW 1.1 license](https://huggingface.co/nvidia/Cosmos3-Nano-Sim-Auto).

   ```bash
   hf download nvidia/Cosmos3-Nano-Sim-Auto --revision c3fa1378e93710242501a6288d7c9e7c9084a580 \
     --local-dir ~/autoware_data/cosmos3/Cosmos3-Nano-Sim-Auto
   ```

2. Set up the renderer's environment. FlashDreams builds an AV1 codec on the host, which needs a C compiler and `yasm`. [NVIDIA/cosmos](https://github.com/NVIDIA/cosmos) provides the renderer of the world model's control images (`cosmos_auto`), and only its directory is checked out.

   ```bash
   sudo apt-get install -y build-essential yasm
   mkdir -p ~/autoware_simulation
   cd ~/autoware_simulation
   git clone https://github.com/NVIDIA/flashdreams.git
   git -C flashdreams checkout 5b23817
   (cd flashdreams && uv sync --frozen --inexact --python 3.12 \
     --package flashdreams-cosmos3-nano-sim-auto --package flashdreams --group cuda13)
   git clone https://github.com/autowarefoundation/cosmos-canvas.git
   git -C cosmos-canvas checkout 780883f
   git clone --filter=blob:none --sparse https://github.com/NVIDIA/cosmos.git
   git -C cosmos checkout 0f3f45a
   git -C cosmos sparse-checkout set skills/cosmos3-inference-simulation-auto/scripts/wsm
   uv venv -p flashdreams/.venv/bin/python canvas-venv
   SP=canvas-venv/lib/python3.12/site-packages
   echo "import site; site.addsitedir('$PWD/flashdreams/.venv/lib/python3.12/site-packages')" > $SP/zz_flashdreams.pth
   printf '%s\n' $PWD/cosmos/skills/cosmos3-inference-simulation-auto/scripts/wsm $PWD/cosmos-canvas \
     > $SP/cosmos_canvas_src.pth
   uv pip install -p canvas-venv/bin/python 'carla-canvas[ros]==0.4.0' 'roadgen>=0.46' 'moderngl>=5.10' 'python-pycg>=0.7' \
     mpire minio 'shapely>=2.1' hydra-core omegaconf termcolor webdataset trimesh imageio matplotlib pyquaternion ray
   ```

## Set up carla_canvas for the scenario runner and the interface

The scenario runner loads `carla_canvas` as a Python package. The interface in the dev container loads its plugin, which you copy to `~/autoware_data/`:

```bash
cd ~/autoware_carla_scenario
uv pip install carla-canvas==0.4.0
cp $(uv run --no-sync python -c "import carla_canvas, os; print(os.path.dirname(carla_canvas.__file__))")/_native/libcarla_canvas_plugin.so \
  ~/autoware_data/
```

## Write the carla_canvas configuration

The scenario runner, the interface, and the renderer read one `carla_canvas` configuration file. Save it as `~/autoware_data/carla_canvas_sim_auto.yaml`, and replace `<user>` with your user name:

```yaml
renderer:
  backend: cosmos_canvas.sim_auto:Cosmos3Renderer
  endpoint: localhost:50051
  startup_timeout: 900
  timeout: 600
  options:
    checkpoint: /home/<user>/autoware_data/cosmos3/Cosmos3-Nano-Sim-Auto
    engine: flashdreams
    cameras: [camera_front_wide_120fov]
    caption: >-
      In bright daylight under a blue sky dotted with small white clouds, the ego vehicle
      drives along a wide, dry two-way avenue with a double yellow center line and white
      dashed lane lines. A light-blue sedan is parked at the right curb ahead. Brownstone
      apartment buildings with front stoops, street trees and lamp posts with colorful
      museum banners line the right sidewalk, while a tall pale hotel with a blue
      billboard, a parked truck, blue portable toilets and chain-link fences hung with
      blue tarps stand on the left. The ego vehicle crosses a stop line and continues
      straight through a signalized intersection whose traffic signals, on mast arms and
      corner poles, show green. Beyond it, a building wrapped in scaffolding and green
      construction fabric stands on the right, and palm trees and a low seafront railing
      close the end of the street. A few cars drive ahead and on the cross street.
    horizon_seconds: 90
    seed: 0
    resolution: "480"
    actors: ["vehicle.*", "walker.pedestrian.*"]
    lanelet2_map: /home/<user>/autoware_data/maps/autoware_maps/Town10HD_Opt/lanelet2_map.osm
    traffic_light_states: /perception/traffic_light_recognition/external/traffic_signals
sensors:
  - { type: sensor.camera.rgb, role_name: camera0 }
ros:
  backend: cyclonedds
  publish_clock: false
```

The caption describes this scenario's drive on `Town10HD_Opt` in the style of NVIDIA's captions: one paragraph of what is in view. For another scene, write what its front camera shows in the same way.

| Setting                        | Meaning                                                                                                                                                 |
| ------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `renderer.backend`             | The renderer: Cosmos3-Nano-Sim-Auto from `cosmos-canvas`                                                                                                |
| `renderer.endpoint`            | Where the renderer listens. You start it yourself before the scenario                                                                                   |
| `renderer.startup_timeout`     | How long loading the model may take                                                                                                                     |
| `options.engine`               | `flashdreams`: the fast engine, for cameras only                                                                                                        |
| `options.cameras`              | The model's cameras to generate. One front camera here                                                                                                  |
| `options.caption`              | The text that the model is conditioned on: the weather, the road, the buildings, the traffic, and the traffic lights in view                            |
| `options.horizon_seconds`      | The length of one generated drive, as the caption states it                                                                                             |
| `options.lanelet2_map`         | Autoware's map of the town. The control images draw the traffic lights where its light heads hang, not at the poles' feet as CARLA's OpenDRIVE has them |
| `options.traffic_light_states` | The topic on which `autoware_carla_interface_v2` publishes CARLA's traffic-light states. `cosmos-canvas` reads it over Cyclone DDS, without ROS         |
| `sensors`                      | The CARLA sensors that `carla_canvas` takes over: the RGB camera whose role name is `camera0`                                                           |
| `ros.publish_clock`            | `false`: CARLA publishes `/clock` itself                                                                                                                |

## Add the camera to the sensor kit

`carla_canvas` takes `camera0` over, and LatentDrive reads it.

1. Copy the sensor kit of `autoware_carla_interface_v2`:

   ```bash
   cp ~/autoware/src/index/autoware_carla_interface_v2/autoware_carla_interface_v2/config/sensor_kit.yaml \
     ~/autoware_data/sensor_kit_camera0_sim_auto.yaml
   ```

2. Add the camera under `sensors:` in the copy. The world model generates only its own cameras, so the CARLA camera must be exactly one of them: 832 x 480 with a 120° field of view is its front wide camera at the `480` resolution.

   ```yaml
   sensors:
     # ... the kit's other sensors ...
     camera0:
       blueprint: sensor.camera.rgb
       parent: base_link
       pose: { x: 1.50207, y: -0.009, z: 1.887, pitch: -0.030020, yaw: 0.028798 }
       frame_id: camera0/camera_optical_link
       topic: /sensing/camera/camera0
       attributes:
         { fov: 120.0, image_size_x: 832, image_size_y: 480, sensor_tick: 0.1, role_name: camera0 }
   ```

## Start CARLA

Start CARLA as in [Start CARLA](carla-1-0-tutorial.md#start-carla).

## Start cosmos-canvas

Start the renderer with the Cyclone DDS settings of the dev container (`~/cyclonedds.xml`, copied in [Start CARLA](carla-1-0-tutorial.md#start-carla)). Without them, the camera never reaches Autoware.

```bash
cd ~/autoware_simulation
CYCLONEDDS_URI=file://$HOME/cyclonedds.xml \
  canvas-venv/bin/carla-canvas serve --config ~/autoware_data/carla_canvas_sim_auto.yaml
```

The renderer loads the model when the scenario loads the world. Leave it running across scenarios.

## Run a sample scenario

`autoware_carla_scenario` runs the scenario and starts Autoware as on the CARLA 1.0 page. Here both the runner and the interface load `carla_canvas`.

1. Run the straight drive through the junction of `Town10HD_Opt`, from lanelet 860 through 4503 into 1172. Replace `~/autoware` with your workspace.

   ```bash
   cd ~/autoware_carla_scenario
   uv run --no-sync scenario \
     scenario=intersection_passing/straight map=town10hd_opt \
     ego.spawn_lanelet_id=860 ego.spawn_s=3.0 \
     'scenario.expected_route_lanelet_ids=[4503,1172]' \
     ego.goal_lanelet_id=1172 ego.goal_s=10.0 \
     ego.vehicle_type=vehicle.lincoln.mkz \
     ego.entity=autoware ego.native_autoware_interface=true \
     autoware.launcher.type=docker \
     autoware.launcher.workspace=$HOME/autoware \
     autoware.launcher.build=never \
     server.max_tick_rate_hz=null autoware.ready_timeout_ticks=12000 \
     'autoware.launcher.launch=[autoware_carla_interface_v2,autoware_carla_scenario.launch.xml,"map_path:=/home/aw/autoware_data/maps/autoware_maps/Town10HD_Opt","sensor_kit_file:=/home/aw/autoware_data/sensor_kit_camera0_sim_auto.yaml","planning_setting:=latentdrive","latentdrive_engine:=/home/aw/autoware/src/autoware_latent_drive/models/engine/camfront-rptw-lane2-e1-mixed.engine","latentdrive_start_assist_speed_mps:=2.0"]' \
     scenario.min_speed_kmh=null background_traffic.enabled=true autoware.boot_timeout_s=900 \
     canvas.config=$HOME/autoware_data/carla_canvas_sim_auto.yaml \
     +autoware.launcher.env.CARLA_CANVAS_CONFIG=/home/aw/autoware_data/carla_canvas_sim_auto.yaml \
     +autoware.launcher.env.TYPESAFE_CARLA_SENSOR_PLUGIN=/home/aw/autoware_data/libcarla_canvas_plugin.so
   ```

   The settings that this page changes or adds to the run of the CARLA 1.0 page:

   | Setting                                                   | Why                                                                                                       |
   | --------------------------------------------------------- | --------------------------------------------------------------------------------------------------------- |
   | `server.max_tick_rate_hz=null`                            | No real-time cap: the renderer already holds each tick                                                    |
   | `autoware.ready_timeout_ticks`, `autoware.boot_timeout_s` | Autoware and the world model take longer to start                                                         |
   | `sensor_kit_file`                                         | The kit with `camera0` as the world model's front camera                                                  |
   | `planning_setting:=latentdrive`                           | LatentDrive generates the trajectory candidates. Needs the bridge's patch to `autoware_launch`            |
   | `latentdrive_start_assist_speed_mps:=2.0`                 | Follows the route at 2 m/s until the ego reaches 1.5 m/s. See [Limitations](#limitations)                 |
   | `scenario.min_speed_kmh=null`                             | Turns off the scenario's check that the ego stays above 3 km/h: the ego starts from a standstill          |
   | `background_traffic.enabled=true`                         | Other cars drive around the ego, and the world model draws them from their boxes                          |
   | `canvas.config`                                           | The runner loads `carla_canvas`, and the next tick waits until the camera has been rendered and published |
   | `CARLA_CANVAS_CONFIG`, `TYPESAFE_CARLA_SENSOR_PLUGIN`     | The interface loads `carla_canvas`, which takes `camera0` over from CARLA                                 |

   Autoware takes about a minute to start, localize, and report ready, and the scenario starts:

   ```text
   The Autoware stack took the mission after 18.8 s; waiting, still at about real time, for it to localize
   Autoware reported in via ReportReadiness (localized, not ready yet)
   Autoware reported ready via ReportReadiness
   [IntersectionPassingScenario] === Tick loop start ===
   [IntersectionPassingScenario] Result: PASSED — Entity 'Ego' is on road '5' (any lane) (s=0.03, t=-5.79) at 17.80s (17.80s)
   ```

   In the Autoware log, `autoware_carla_interface_v2` logs `[carla_canvas] rendering with 'cosmos3' 0.1.0 (carla_canvas 0.4.0) at localhost:50051` and `Traffic lights: 15 of 15 assigned to Autoware groups`. Every 10 simulated seconds, the bridge reports that LatentDrive got a frame and planned ten times a simulated second:

   ```text
   latentdrive_bridge]: frames 224, plans 180 (0 start assist); plan lag (sim) median 50 ms max 100 ms; jpeg 1.2 ms
   ```

   The renderer logs the traffic lights that it draws from the map and, once the interface publishes them, their states. This scenario keeps every light green. Then the renderer logs one line for each 0.4 simulated seconds that it generates, and `chunk 0` appears once per drive:

   ```text
   [carla_canvas] traffic lights: 43 heads from /home/<user>/autoware_data/maps/autoware_maps/Town10HD_Opt/lanelet2_map.osm, in place of the OpenDRIVE's signals
   [carla_canvas] traffic-light states from /perception/traffic_light_recognition/external/traffic_signals (DDS domain 0, 30 groups)
   [carla_canvas] traffic-light heads: 43 green_solid
   [carla_canvas] chunk 30 (11.6-12.0 s): {'controls': 0.06, 'encode': 0.0, 'generate': 0.69, 'decode': 0.01}
   ```

   One simulated second took about 2.7 seconds on one NVIDIA RTX PRO 6000 Blackwell, and about 2.8 seconds on three NVIDIA H100 GPUs.

   The results and the logs, including the output of Autoware (`autoware-000-intersection_passing.log`), are written under `outputs/<date>/<time>/`.

   This video shows a longer drive with the same setup and a caption for that route: straight through a junction, a right turn at the next one, and straight through another, about 250 m. CARLA's chase camera and Autoware's RViz are at the top. CARLA's own front camera, the world model's control image, and the generated camera are at the bottom:

   [![Autoware in CARLA 1.0 with a world-model camera: a longer drive on Town10HD_Opt](https://img.youtube.com/vi/pcHihrzWXzc/maxresdefault.jpg)](https://youtu.be/pcHihrzWXzc)

## Limitations

- **Cameras.** Only the world model's own cameras can be generated: front wide 120°, cross left and right 120°, rear left and right 70°, and front and rear telephoto 30°. The generated image keeps the model's fisheye lens, while the published `CameraInfo` describes a pinhole camera of the same field of view.
- **Traffic lights in the image.** The generated camera shows the state of a light only when the light is about 25 pixels tall or more in the image. The lights at the far side of a junction are about 10 pixels tall and rarely show it. LatentDrive sees the lights only in the camera, so it does not stop for a red light by itself. Autoware's trajectory modifier stops at red lights from the states that the interface publishes.
- **Speed.** The world model is slower than real time, so the scenario runs slower than real time too.
- **Start assist.** The public LatentDrive model was trained on driving data from Japan, and from a standstill it plans to stay where it is. While the ego is slower than 1.5 m/s, the bridge follows the route centerline at the start-assist speed instead of LatentDrive's plan.
- **Crossing traffic.** The sample scenario sets every traffic light to green and freezes it. With `background_traffic.enabled=true`, the cars on the crossing roads also have green and can drive into a junction in front of the ego. Autoware's autonomous emergency braking then slows the ego down, but a collision can still happen. Without background traffic, no cars cross, but the world model then has no other cars to draw.

## Troubleshooting

| Symptom                                                                                                                                                              | Cause and fix                                                                                                                                                                                                                                                                     |
| -------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| The renderer refuses `camera0`: `... which is none of the generated cameras`                                                                                         | The camera is not 832 x 480 with a 120° field of view. See [Add the camera to the sensor kit](#add-the-camera-to-the-sensor-kit)                                                                                                                                                  |
| The ego never moves after Autoware engages, with LatentDrive                                                                                                         | Start assist is off. Set `latentdrive_start_assist_speed_mps:=2.0`                                                                                                                                                                                                                |
| The ego never moves, and the LiDAR detector's container aborted (`cudaErrorNoKernelImageForDevice`)                                                                  | Autoware's CUDA packages have no code for this GPU, for example an NVIDIA H100 (sm_90). Rebuild them with `-DCUDA_NVCC_FLAGS="-gencode;arch=compute_90,code=sm_90"`                                                                                                               |
| `Traffic lights: 0 of 15 assigned to Autoware groups` in the Autoware log                                                                                            | `autoware_carla_interface_v2` is older than `cd6ce14`, with the map revision that `autoware_carla_scenario` pins. Update the interface                                                                                                                                            |
| The ticks do not wait for the camera: LatentDrive gets fewer than 10 frames a second, and the generated drive restarts                                               | `carla-canvas` is older than 0.4.0 somewhere: in the runner, in the interface's plugin, or in the renderer. Use 0.4.0 in all three                                                                                                                                                |
| Autoware never reports ready, and `latentdrive_bridge` keeps logging `frames 0, plans 0`                                                                             | The renderer does not use the Cyclone DDS settings of the dev container, so its camera never reaches Autoware. Start it with `CYCLONEDDS_URI=file://$HOME/cyclonedds.xml`                                                                                                         |
| Most Autoware processes die right after launch with `Failed to find a free participant index for domain 0`, after `selected interface "lo" is not multicast-capable` | The host's loopback has no multicast, for example after a reboot. The scenario runner's Autoware container cannot turn it on, but the dev container does when it starts. Start the dev container, or run `sudo ip link set lo multicast on`, then restart CARLA and the renderer  |
| The runner repeats `ERROR: streaming client: exception in stream callback: std::bad_array_new_length` and never stops                                                | The CARLA server is a nightly build, not the 1.0 release that the CARLA client speaks to. Install the 1.0 release as on the CARLA 1.0 page, or set `TYPESAFE_CARLA_CARLA_REF=ue58-dev` for the runner and `+autoware.launcher.env.TYPESAFE_CARLA_CARLA_REF=ue58-dev` for Autoware |
