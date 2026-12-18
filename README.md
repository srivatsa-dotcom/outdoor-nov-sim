# Field navigation simulator

Pin your live location (or any spot), build a Gazebo Harmonic world from the real terrain there, and drive a robot on it from the browser. It runs on **ROS 2 Humble** and **ROS 2 Jazzy**; pick either distro in the UI.

```
browser (map, 3D view, controls)
   │  http://localhost:8080
 nginx ──/humble/…──► humble container: API :8000 + rosbridge :9090 → Gazebo Harmonic, ros_gz_bridge, navigator
       └─/jazzy/… ──► jazzy  container: same, on ROS 2 Jazzy
```

## Run it

You need Linux with Docker and the Compose plugin. A GPU is optional but makes sensors smoother.

```bash
docker compose up --build
```

Then open **http://localhost:8080**. Live location only works on `localhost` or over https.
On another device on your network, paste coordinates instead.

To run only one distro:

```bash
docker compose up --build humble web
```

With an NVIDIA GPU (needs the NVIDIA Container Toolkit):

```bash
docker compose -f docker-compose.yml -f docker-compose.gpu.yml up --build
```

To watch the real Gazebo window (on Linux with X11):

```bash
xhost +local:docker
```

```bash
docker compose exec humble bash -c "source /opt/ros/humble/setup.bash && gz sim -g"
```

## Use it

1. **Field.** Click *Use my live location*, tap the map, or paste `lat, lon` or a full Google Maps link (the place pin is used, not the map view's centre). Pick the area size and click *Build terrain here*.
   - Elevation comes from AWS Terrain Tiles (free, no key). It's about 5 m resolution in most places, better in parts of the US.
   - Ground imagery comes from Esri World Imagery at street level (zoom 19, about 0.3 m per pixel, sharp enough to see roads and lane markings) for fields up to about 1 km; bigger fields use a coarser zoom. Check Esri's terms for your use, or set `IMAGERY=none` to use a plain grass texture.
   - Buildings come from Overture Maps (OpenStreetMap + Google Open Buildings + Microsoft footprints, free, no key) as solid blocks in Gazebo and the 3D view, with a fallback to the OSM Overpass API. Heights use the source's height or floor count, or 7 m when unknown. The robot spawns on open ground nearest the pin.
   - Roads (from OpenStreetMap via Overture Maps) are laid on the ground as strips with a close-up surface texture: **cement**, **asphalt** or **dirt**. Cement vs asphalt is guessed from the colour of the satellite photo under each road (cement roads look light grey from above), so check a few roads and tell us if one is wrong. Footpaths and cycle paths are not drawn yet.
   - **Google 3D tab** (optional): Google's photorealistic 3D city in the browser with the live robot and goal drawn on it. Paste a Google Maps Platform API key with the **Map Tiles API** enabled, restricted to `http://localhost:8080/*`. The key is kept in your browser only. Google bills use beyond its free monthly allowance. Google's terms don't allow copying these tiles into other tools, so Gazebo uses the footprint buildings above.
   - The world gets real GPS coordinates (`spherical_coordinates`), so the `/navsat` sensor reports true latitude and longitude.
2. **Robot.** Pick a built-in robot or upload your own (see below).
3. **Simulation.** Click *Start in Gazebo*. Open *Gazebo log* if something goes wrong.
4. **Control.** Choose one of four modes:
   - **Joystick:** an on-screen stick, a gamepad, or the W A S D keys (Q and E to climb).
   - **Levers:** forward, turn and climb sliders that spring back to zero.
   - **Buttons:** hold-to-drive arrows, plus up/down for drones and wave/arms for humanoids.
   - **Text:** commands such as `forward 3`, `back 2`, `left 90`, `right 45`, `up 5`, `down 2`, `goto 46.8139, -71.208`, `speed 1.2`, `wave`, `arms 90`, `home`, `stop`.

   To send a GPS goal by tapping, turn on *Tap the map to send a GPS goal*.

## Robots

| Built-in | How it moves |
|---|---|
| 2-wheel drive | Gazebo DiffDrive with casters. Lidar, IMU and GPS. |
| 4-wheel drive | Skid-steer DiffDrive. Lidar, IMU and GPS. |
| Semi-humanoid | 4-wheel base with a torso and arms on position controllers. |
| Humanoid | A body on a hidden wheeled base. Legs and arms animate as it moves. **This is not balance-controlled walking.** Real bipedal locomotion needs your own controller in an uploaded robot. |
| Drone | The Gazebo X3 quadcopter with MulticopterVelocityControl. It downloads from Gazebo Fuel on first run. |

### Upload your own

Zip a folder that contains `model.sdf` (with `model.config`) or a `.urdf`, plus its meshes. Optionally add `robot.yaml`:

```yaml
name: my_rover
type: wheeled          # wheeled | drone | humanoid | semi_humanoid | other
cmd_topic: /my_rover/cmd_vel   # Gazebo Twist topic your model's own plugin listens on
cmd_interface: gz      # or "ros" if a ROS controller (e.g. ros2_control) subscribes to cmd_topic
enable_topic: /my_drone/enable # drones: Gazebo Boolean topic, sent true at start
max_speed: 1.5
spawn_z: 0.3
```

Your model must include its own drive plugin (DiffDrive, MulticopterVelocityControl, gz_ros2_control and so on).
Meshes resolve as `model://<top folder>/…` or `package://<top folder>/…`.

The server checks each zip: no paths that escape the folder, no symlinks, under 300 MB and 1 GB unpacked, and topic names validated.

## ROS interface

Everything uses standard message types, so RViz, `ros2 topic` or your own nodes can work alongside the UI.
Use `ROS_DOMAIN_ID=11` for Humble and `12` for Jazzy.

| Topic | Type | Notes |
|---|---|---|
| `/teleop/cmd_vel` | geometry_msgs/Twist | manual drive (0.5 s deadman) |
| `/nav/cmd` | std_msgs/String (JSON) | `{"op":"goto","lat":..,"lon":..}`, `move`, `turn`, `climb`, `stop`, `speed`, `arms`, `wave` |
| `/nav/state` | std_msgs/String (JSON) | pose, lat/lon, mode, distance to goal |
| `/robot/cmd_vel` | geometry_msgs/Twist | what reaches Gazebo |
| `/navsat`, `/imu`, `/scan` | sensor_msgs | built-in robots |
| `/sim/poses` | tf2_msgs/TFMessage | ground-truth poses from Gazebo |

## Current limits

- Navigation drives straight toward the goal and steers around obstacles its lidar sees. There is no global path planner over the terrain yet.
- Localisation uses Gazebo ground truth. For a realistic GPS stack, add `robot_localization` (navsat_transform) and Nav2's GPS waypoint follower on `/navsat` and `/imu`.
- Building heights are estimates where the source has none, and buildings missing from every footprint source won't appear in Gazebo. Trees are not added yet.
- Without a GPU, the lidar renders in software, so it is slower.

## Tests

These cover the parts that run without Gazebo: world and robot SDF, zip safety, the navigator logic and the HTTP API.

```bash
python3 -m unittest discover tests
```
