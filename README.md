# gazebo_vsm

Gazebo `SystemPlugin` (`libgazebo_vsm.so`) that bridges multiple Gazebo simulations over [VirtualSpaceMeshnet](https://github.com/wzli/VirtualSpaceMeshnet) (`vsm::MeshNode`), accompanied by a multi-container ROS Melodic / Husky demo package (`gazebo_vsm_demo`).

## Overview & Architecture

`GazeboVsm` registers itself as a Gazebo `SystemPlugin` (`GZ_REGISTER_SYSTEM_PLUGIN(GazeboVsm)`) rather than a world or model plugin, and is loaded via Gazebo's `-s libgazebo_vsm.so --vsm-config=<path>` command-line flags.

```mermaid
flowchart LR
    World["Gazebo World (Local)"]
    Plugin["GazeboVsm (SystemPlugin)"]
    Node["vsm::MeshNode (ZmqTransport)"]
    Remote["Remote Gazebo Instances"]

    World -- "WorldCreated / AddEntity / WorldUpdateEnd" --> Plugin
    Plugin -- "SetState / InsertModelString / RemoveModel" --> World
    Plugin -- "updateEntities / req & rep (bzip2)" --> Node
    Node -- "onVsmUpdate / readEntities / req & rep" --> Plugin
    Node <--> Remote
```

How synchronization works:

- **Entity tracking & remapping**: On `AddEntity`, optional `remapped_entities` entries rename spawned models before matching against `synced_entities` ECMAScript regex patterns (first match wins). The configured `tracked_entity` drives the mesh node's 2D `(x, y)` coordinates on `WorldUpdateEnd`.
- **State broadcast**: For each local synced entity whose rule does not use `filter: 0` (`vsm::Filter::ALL`), `GazeboVsm` serializes its `physics::ModelState` to SDF XML, compresses it with bzip2 (`gazebo_vsm/include/gazebo_vsm/bzip2.hpp`), and broadcasts it via `vsm::MeshNode::updateEntities(...)` on `WorldUpdateEnd`. Entities removed from the local world are broadcast with `expiry = 0`.
- **Remote state application**: On `WorldUpdateBegin`, `GazeboVsm` reads updates from `vsm::MeshNode::readEntities(...)`, skips self-generated updates (`hops == 0`), deletes locally tracked models missing from the VSM egosphere (unless just added), decompresses remote payloads, parses `<model>` XML into `physics::ModelState` via `pugixml` (`parseModelState` / `parseSdf`), and applies them with `SetState(...)`.
- **On-demand model spawning**: When `onVsmUpdate` sees a new remote entity (`hops != 0`, not deleted in the previous round), it queues an `EntityRequest`. The plugin exchanges FlatBuffers `vsm::NodeInfo` messages on ZeroMQ topics `req` and `rep`: the owner strips `<plugin>` tags (`remove_plugins`), bzip2-compresses the model SDF, and sends it in 1024-byte chunks; the requester reassembles, decompresses, and calls `InsertModelString("<sdf version='1.6'>" + sdf + "</sdf>")`.
- **Transport thread**: A detached thread drives `vsm::ZmqTransport` with `poll(vsm::msecs(-1))`.

## Requirements

Versions and packages below reflect `docker/Dockerfile`, `gazebo_vsm/CMakeLists.txt`, and `package.xml`:

- **ROS & Gazebo**: ROS Melodic (`ros:melodic`) with Gazebo 9 (`gazebo9`, `libgazebo9-dev`, `ros-melodic-gazebo-ros`, `ros-melodic-gazebo-ros-pkgs`, `ros-melodic-gazebo-ros-control`, `ros-melodic-xacro`)
- **Build tools**: CMake (`>= 2.8.3`), `catkin` (`python-catkin-tools`)
- **`gazebo_vsm` dependencies**:
  - `yaml-cpp` (`libyaml-cpp-dev`)
  - `pugixml` (`libpugixml-dev`)
  - Boost `iostreams` (bzip2 filter; `find_package(Boost REQUIRED COMPONENTS iostreams)` in `gazebo_vsm/CMakeLists.txt`, `libboost-dev` in `docker/Dockerfile`)
  - Git / network access at CMake configure time to fetch [`VirtualSpaceMeshnet`](https://github.com/wzli/VirtualSpaceMeshnet) (`GIT_TAG convex_hull`) via `ExternalProject_Add`, which builds with `-DZMQ_BUILD_DRAFT_API=1` and `-DCMAKE_CXX_FLAGS="-fPIC"`, links `libvsm.a` and `libquickhull.a`, and installs `libzmq.so*`
- **`gazebo_vsm_demo` dependencies**:
  - `roscpp`, `actionlib`, `std_srvs`, `move_base_msgs`
  - Runtime: `gazebo_vsm`, `husky_gazebo` (`ros-melodic-husky-simulator`), `husky_navigation` (`ros-melodic-husky-navigation`)
- **Docker image extras** (`docker/Dockerfile`):
  - `osrf/gazebo_models` and `osrf/gzweb` (built with Node.js 10.x, `xvfb`, `imagemagick`, `libjansson-dev`, `libtinyxml-dev`, `pkg-config`, `psmisc`)

## Build & Run

### Catkin Workspace

Clone this repository into a catkin workspace (or copy `gazebo_vsm` and `gazebo_vsm_demo` into `src/`, as `docker/Dockerfile` does) and build with `catkin`:

```bash
cd <catkin_ws>/src
git clone https://github.com/wzli/gazebo_vsm.git
cd ..
source /opt/ros/melodic/setup.bash
catkin init
catkin build -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

### Docker Compose Demo

`docker/docker-compose.yaml` (Compose format `2.3`) builds `gazebo_vsm_demo` from `docker/Dockerfile`, scales `sim_node` to 2 containers, exposes container port `8080` (for GzWeb), and sets `VSM_RANGE=10`, `VSM_EXPIRY=10000`, and `VSM_VERBOSITY=2`:

```bash
cd docker
docker-compose up --build
```

Use `docker-compose ps` to inspect the host ports mapped to container port `8080` for each instance's GzWeb viewer.

`docker/entrypoint.sh` sets these defaults from the container IP (`hostname -i`) before starting GzWeb (`npm start`) and launching `gazebo_vsm_demo.launch`:

| Variable | Default in `docker/entrypoint.sh` |
| --- | --- |
| `VSM_HOST` | `$(hostname -i)` |
| `VSM_PORT` | `11511` |
| `VSM_BOOTSTRAP_PEER` | `${VSM_HOST%.*}.2:$VSM_PORT` |
| `VSM_ID` | `$((${VSM_HOST##*.} - 2))` |
| `VSM_NAME` | `robot_$VSM_ID` |
| `SPAWN_X` | `$VSM_ID` |
| `SPAWN_Y` | `-$VSM_ID` |
| `SPAWN_YAW` | `1.57` |

## Configuration & Usage

### Loading the Plugin

`GazeboVsm` does not take custom SDF `<plugin>` XML parameters (`parseSdf` in `gazebo_vsm/src/gazebo_vsm.cpp` is an internal helper that converts incoming `<model>` state XML into `sdf::ElementPtr` for `physics::ModelState::Load`). Instead, pass the plugin library and YAML config path via Gazebo command-line arguments:

```xml
<include file="$(find gazebo_ros)/launch/empty_world.launch">
  <arg name="extra_gazebo_args" value="-s libgazebo_vsm.so --vsm-config=$(find gazebo_vsm_demo)/config/vsm_config.yaml"/>
</include>
```

### `vsm_config.yaml` Options

Any YAML scalar value beginning with `$` is substituted from the process environment (`GazeboVsm::envSubstitute`). Required fields throw `std::runtime_error` if missing or empty; empty entries in `bootstrap_peers` are skipped.

| Key | Required | Demo Value | Description |
| --- | --- | --- | --- |
| `name` | No | `$VSM_NAME` | Display name of this mesh node. |
| `address` | Yes | `$VSM_HOST` | Reachable hostname or IP address advertised to peers. |
| `bootstrap_peers` | No | `["$VSM_BOOTSTRAP_PEER"]` | List of `<address>:<port>` peer endpoints (prefixed with `<protocol>://`). |
| `port` | Yes | `$VSM_PORT` | Port bound by `ZmqTransport` (`<protocol>://*:<port>`). |
| `protocol` | Yes | `udp` | Transport protocol (`udp` or `tcp`; `vsm_config.yaml` notes `tcp is buggy ATM`). |
| `initial_coordinates` | No | `[0, 0]` | Initial 2D simulation center `[x, y]` in meters (defaults to `[0, 0]`). |
| `group_mask` | Yes | `0xFFFFFFFF` | Bitmask parsed with `std::stoul(..., 0, 0)`; peers connect only with shared bits. |
| `peer_update_interval` | Yes | `500` | Peer update beacon interval in milliseconds. |
| `tracking_duration` | Yes | `20` | Number of peer update intervals to retain known peers. |
| `entity_expiry_interval` | Yes | `500` | Polling interval for expired entities in milliseconds. |
| `timestamp_lookup_size` | Yes | `1024` | Max stale entity timestamps stored to reject duplicate updates. |
| `entity_updates_size` | Yes | `0` | Entities payload size cap in bytes (comment notes ~600 B message overhead). |
| `verbosity` | Yes | `$VSM_VERBOSITY` | Log level: `0` Trace, `1` Debug, `2` Info, `3` Warn, `4` Error, `5` Fatal. |
| `tracked_entity` | No | `$VSM_NAME` | Local entity name whose `(x, y)` pose updates mesh node coordinates. |
| `remapped_entities` | No | `"/": $VSM_NAME` | Map of spawned entity name to replacement name applied on `AddEntity`. |
| `synced_entities` | Yes | See below | Ordered list of sync rules; first matching `name_pattern` wins. |

Each entry under `synced_entities` requires:

| Key | Description |
| --- | --- |
| `name_pattern` | ECMAScript regex (`std::regex`) matched against the (post-remap) entity name. |
| `filter` | `0` (`vsm::Filter::ALL`, receive/forward only; not broadcast locally), `1` (broadcast using nearest routing filter). |
| `hop_limit` | Maximum hop count (`0` for unlimited). |
| `range` | Synchronization range in meters (`0` for unlimited). |
| `expiry` | Entity expiry duration (demo uses `VSM_EXPIRY=10000`). |

In `gazebo_vsm_demo/config/vsm_config.yaml`, `$VSM_NAME` uses `filter: 1` (broadcast locally), `robot.*` uses `filter: 0` (receive/forward remote robots), and `Construction.*`, `Dumpster.*`, and `box.*` use `filter: 1` with fixed ranges (`20`, `20`, `10`).

### Running the Demo Manually

Set the environment variables referenced by `gazebo_vsm_demo/config/vsm_config.yaml` and launch `gazebo_vsm_demo.launch` on each instance:

```bash
export VSM_NAME=robot_0
export VSM_HOST=<this-host-ip>
export VSM_PORT=11511
export VSM_BOOTSTRAP_PEER=<peer-ip>:11511
export VSM_RANGE=10
export VSM_EXPIRY=10000
export VSM_VERBOSITY=2

roslaunch gazebo_vsm_demo gazebo_vsm_demo.launch x:=0 y:=0 yaw:=1.57
```

`gazebo_vsm_demo.launch` also reads `SPAWN_X`, `SPAWN_Y`, and `SPAWN_YAW` via `$(optenv ...)` (defaulting to `0`, `0`, `0`). It starts `clearpath_playpen.world` with `gui:=false`, spawns a Husky (`laser_enabled:=false`, `kinect_enabled:=false`), starts `move_base_mapless_demo.launch`, and runs the `random_walk` node (private params: `~frame` default `"odom"`, `~min_x` `-10.0`, `~min_y` `-10.0`, `~max_x` `10.0`, `~max_y` `10.0`).

### Runtime Notes

- Multiple Gazebo worlds in a single process are not supported (`onWorldCreated` throws `std::runtime_error`).
- Gazebo `step`, `stop`, `time reset`, and `world reset` events throw `std::runtime_error` (the `pause` event throw is commented out in `gazebo_vsm.cpp`).
- On Linux, `SIGSEGV` and `SIGABRT` handlers print a backtrace via `backtrace_symbols_fd` before exiting.
- `gazebo_vsm_demo/config/vsm_config.yaml` notes that `tcp` transport is currently buggy; use `udp`.

## Project Structure

| Path | Description |
| --- | --- |
| `gazebo_vsm/CMakeLists.txt` | Builds `libgazebo_vsm.so`, fetches and links `VirtualSpaceMeshnet` (`convex_hull`), installs `libzmq.so*`. |
| `gazebo_vsm/package.xml` | Catkin manifest exporting Gazebo `plugin_path` and `gazebo_media_path`. |
| `gazebo_vsm/include/gazebo_vsm/gazebo_vsm.hpp` | `gazebo::GazeboVsm` `SystemPlugin` class declaration and `LogCode` enum. |
| `gazebo_vsm/include/gazebo_vsm/bzip2.hpp` | Boost iostreams bzip2 compression/decompression helpers. |
| `gazebo_vsm/src/gazebo_vsm.cpp` | Plugin implementation (config loading, VSM mesh integration, state sync, chunked SDF req/rep). |
| `gazebo_vsm_demo/CMakeLists.txt` | Builds the `random_walk` executable and installs launch/config files. |
| `gazebo_vsm_demo/package.xml` | Catkin manifest depending on `gazebo_vsm`, `husky_gazebo`, and `husky_navigation`. |
| `gazebo_vsm_demo/config/vsm_config.yaml` | Sample VirtualSpaceMeshnet configuration for multi-robot Husky simulation. |
| `gazebo_vsm_demo/launch/gazebo_vsm_demo.launch` | Launches Gazebo with `libgazebo_vsm.so`, Husky spawn, `move_base`, and `random_walk`. |
| `gazebo_vsm_demo/src/random_walk.cpp` | ROS action client sending random `move_base` goals and clearing costmaps on failure. |
| `docker/Dockerfile` | ROS Melodic + Gazebo 9 + GzWeb + Husky + catkin build image. |
| `docker/docker-compose.yaml` | Two-node Compose v2.3 demo setup exposing port `8080`. |
| `docker/entrypoint.sh` | Computes default VSM/spawn env vars from container IP, starts GzWeb and `roslaunch`. |
| `.clang-format` | Repository C++ formatting rules. |

## Related Repositories

- [`wzli/VirtualSpaceMeshnet`](https://github.com/wzli/VirtualSpaceMeshnet) — mesh networking library fetched by `gazebo_vsm/CMakeLists.txt` (`GIT_TAG convex_hull`)
- [`wzli/PrimordialParticlesDemo`](https://github.com/wzli/PrimordialParticlesDemo) — related repository by the same author
