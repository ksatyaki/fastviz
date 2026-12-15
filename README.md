<img src="LOGO.png" alt="Logo" width="500"/>

A Rust-based ROS2 visualizer built on `wgpu` + `egui`. RViz alternative.

<img src="Screenshot.png" alt="Screenshot" width="720"/>

## Install

### Any Linux distro (pixi)

fastviz is published as a conda package on the [`ksatyaki/fastviz` channel on prefix.dev](https://prefix.dev/channels/@ksatyaki/fastviz), built against [RoboStack](https://robostack.github.io). It works on Fedora, Arch, Ubuntu, etc. and needs no system ROS install. Install [pixi](https://pixi.sh) if you don't have it:

```sh
curl -fsSL https://pixi.sh/install.sh | sh
```

Then install fastviz as a global tool (ROS Jazzy):

```sh
pixi global install -c https://prefix.dev/ksatyaki/fastviz -c robostack-jazzy -c conda-forge ros-jazzy-fastviz
fastviz --mock    # test scene, no ROS traffic needed
```

For ROS Humble, use `-c robostack-humble` and `ros-humble-fastviz`. Upgrade later with `pixi global update`.

To add it to an existing pixi/RoboStack workspace instead:

```sh
pixi workspace channel add https://prefix.dev/ksatyaki/fastviz
pixi add ros-jazzy-fastviz
```

Notes:

- The bundled configs are in `~/.pixi/envs/ros-jazzy-fastviz/share/fastviz/configs/`.
- No need to source a ROS setup script. To see topics from another ROS install (system, Docker, robot), use the same `ROS_DOMAIN_ID` and RMW (the package uses Fast DDS, the ROS default).
- The GPU driver comes from the host, so Vulkan works as it does for any native app.

### Ubuntu (.deb)

Each tagged release publishes Ubuntu 22.04 / ROS Humble and Ubuntu 24.04 / ROS Jazzy artifacts on the [Releases page](../../releases), as both a tarball and a `.deb`. The `.deb` is the fastest path — it declares all runtime dependencies, including the ROS message packages and Vulkan loader, so `apt` pulls them in for you.

Pick the file that matches your distro:

| OS                  | Asset                                            |
| ------------------- | ------------------------------------------------ |
| Ubuntu 22.04 / Humble | `fastviz-humble_<version>-1_amd64.deb`         |
| Ubuntu 24.04 / Jazzy  | `fastviz-jazzy_<version>-1_amd64.deb`          |

```sh
curl -LO "https://github.com/OWNER/REPO/releases/latest/download/fastviz-jazzy_<version>-1_amd64.deb"
sudo apt install ./fastviz-jazzy_<version>-1_amd64.deb
fastviz --config /usr/share/fastviz/configs/default.toml
```

The installed binary has the ROS lib directory baked into its rpath, so you do *not* need to `source /opt/ros/<distro>/setup.bash` before launching it.

Replace `OWNER/REPO` with the repo slug (or just download the asset from the Releases page in a browser). For other install options (tarball, building from source, dev container), see [Dev setup](#dev-setup) below.

## Use

Launch with a config file (with a `.deb` or source build, source ROS2 first; pixi installs don't need it):

```sh
source /opt/ros/jazzy/setup.bash
fastviz --config configs/default.toml
```

Common invocations:

```sh
# TurtleBot 4 Gazebo sim — picks the URDF up off /robot_description
fastviz --config configs/turtlebot4.toml

# Override the reference frame from the CLI (wins over the config file)
fastviz --config configs/default.toml --ref-frame odom

# Load a URDF from a file directly (skips /robot_description)
fastviz --config configs/default.toml --urdf /path/to/robot.urdf
```

### Supported message types

| Topic kind                          | Message                          | Scene primitive  |
| ----------------------------------- | --------------------------------- | ---------------- |
| `[map]`                             | `nav_msgs/OccupancyGrid`         | `Grid`           |
| `[poses]`                           | `geometry_msgs/PoseStamped`      | `Arrow`          |
| `[pose_arrays]`                     | `geometry_msgs/PoseArray`        | `Arrows`         |
| `[paths]`                           | `nav_msgs/Path`                  | `Polyline`       |
| `[scans]`                           | `sensor_msgs/LaserScan`          | `Points`         |
| `[points]`                          | `sensor_msgs/PointCloud2`        | `Points`         |
| `[markers]`                         | `visualization_msgs/Marker`      | mixed primitives |
| `[marker_arrays]`                   | `visualization_msgs/MarkerArray` | mixed primitives |
| `[tf]` (`/tf`, `/tf_static`)        | `tf2_msgs/TFMessage`             | TF tree          |
| `[urdf]` (`/robot_description`)     | `std_msgs/String` + `JointState` | meshes + FK      |

Mesh files referenced from a URDF can be `.stl`, `.obj`, or `.dae` (Collada). `package://` URIs are resolved through `AMENT_PREFIX_PATH`.

### Controls

- Left mouse drag — orbit
- Right mouse drag — pan
- Scroll — zoom
- `F` — reset view
- `T` — top-down view
- `S` — side view
- `Esc` — quit

In-app, the left panel's **Add** button subscribes to a live topic without restarting; **Save config…** writes every displayed topic, its style, the TF axis length, and the current camera view to a `.toml` file; **Load config…** parses a `.toml` file and rebuilds the session from it at runtime (equivalent to restarting with `--config`, but without leaving the app). Right-click an entity row (or select it and click the pinned **Edit size/shape…** button) to open the style editor for its color, size, and — for arrows — head radius.

### CLI

```
fastviz [--ref-frame FRAME] [--config PATH] [--urdf PATH] [--width N] [--height N]
```

`--ref-frame` and `--urdf` win over the matching config-file values when both are set.

### Performance

- MSAA anti-aliasing, the 0.1 m reference-grid lines and soft window shadows are on only with a discrete GPU. On integrated GPUs and CPU rendering (llvmpipe) they cost more than the actual scene.
- The view redraws only when something changes (input, new data, UI animation), plus a slow 2 Hz refresh. The status bar shows the redraw rate (`fps`) and the cost of one frame (`draw`); both update at 2 Hz.
- The side panels are rebuilt only on input or when the entity list changes. Their pixels are kept in a texture and copied into each frame. While a popup or menu overlaps the 3D view, the UI is drawn the normal way instead.
- No discrete GPU but an Intel/AMD built-in one? Make sure its Vulkan driver is installed (`mesa-vulkan-drivers`) and, in Docker, that `/dev/dri` is passed through. `vulkaninfo --summary` should not list only `llvmpipe`.
- `FASTVIZ_PROFILE=1` prints per-stage frame times every 2 s. `--mock` with `FASTVIZ_MOCK_MAP=<cells>` and `FASTVIZ_MOCK_ARROWS=<n>` gives a test scene without ROS.

## Configuration

[configs/default.toml](configs/default.toml) mirrors `RosConfig::default()` and is the source of truth. Other presets live alongside it (e.g. [configs/turtlebot4.toml](configs/turtlebot4.toml)). Key features:

- Each per-message kind (`[map]`, `[poses]`, `[pose_arrays]`, `[paths]`, `[scans]`, `[points]`, `[markers]`, `[marker_arrays]`) takes a `topics = [...]` list.
- A bare `"*"` element enables polled discovery: anything in the ROS graph with the matching message type is auto-subscribed within ~1 s. Works for the per-message kinds above (not `[map]`, which is single-topic).
- Per-topic QoS overrides via `[<kind>.qos."<topic>"]`: `reliability`, `durability`, `depth`.
- Visual style per kind (`arrow`, `paths.style`, `scans.style`, `points.style`).
- Per-topic style overrides for poses, pose_arrays, paths, scans, and points — e.g. `[paths.style."/plan"]` — let one topic in a multi-topic category override the category default's color/size independently of the others. The **Save config…** button in the app writes these automatically once a category has more than one topic (baking in each topic's live color/scale from the entity editor); a category's per-topic map and its flat `style = {...}` default share the same TOML key, so a file uses one form or the other per category, not both.
- `[tf]` block lets you remap `/tf` / `/tf_static` topic names + override their QoS — handy for robots that publish under a namespace.
- `[urdf]` block: set either `path` (URDF/xacro file on disk) or `topic` (`std_msgs/String` topic carrying the URDF XML, typically `/robot_description`). `joint_states_topic` defaults to `/joint_states`.

Example with wildcard scans, a per-topic QoS override on `/map`, and a robot loaded off `/robot_description`:

```toml
reference_frame = "map"

[tf]
topic        = "/tf"
static_topic = "/tf_static"

[urdf]
topic              = "/robot_description"
joint_states_topic = "/joint_states"

[map]
topics = ["/map"]
[map.qos."/map"]
durability  = "transient_local"
reliability = "reliable"

[scans]
topics = ["*"]                # auto-discover every sensor_msgs/LaserScan
style  = { size = 4.0, color = [1.0, 0.95, 0.20] }
```

Example with two path topics that each get their own color (per-topic style):

```toml
[paths]
topics = ["/plan_a", "/plan_b"]

[paths.style."/plan_a"]
width = 0.08
color = [1.0, 0.0, 0.0]

[paths.style."/plan_b"]
width = 0.03
color = [0.0, 0.5, 1.0]
```

## Dev setup

### Tarball install

```sh
tag=$(curl -s https://api.github.com/repos/OWNER/REPO/releases/latest | grep -oE '"tag_name": *"[^"]+"' | cut -d'"' -f4)
# pick `noble-jazzy` or `jammy-humble`
asset="app-${tag}-x86_64-unknown-linux-gnu-noble-jazzy.tar.gz"
curl -L -o fastviz.tar.gz "https://github.com/OWNER/REPO/releases/download/${tag}/${asset}"
tar -xzf fastviz.tar.gz
sudo install -m 0755 "${asset%.tar.gz}" /usr/local/bin/fastviz
```

Replace `OWNER/REPO` with the repo slug (or just download the asset from the Releases page in a browser).

#### Runtime dependencies (tarball only — the .deb pulls these in)

The release binary is dynamically linked. On the host you'll need:

- **ROS2 Humble** (Ubuntu 22.04) or **ROS2 Jazzy** (Ubuntu 24.04) — pick the artifact that matches. Other distros are untested.
- ROS2 message packages used by the subscribers (substitute `humble` for `jazzy` on 22.04):
  ```sh
  sudo apt-get install -y \
    ros-jazzy-tf2-msgs ros-jazzy-nav-msgs ros-jazzy-sensor-msgs \
    ros-jazzy-geometry-msgs ros-jazzy-visualization-msgs
  ```
- **Vulkan loader + an ICD** for `wgpu`:
  ```sh
  sudo apt-get install -y libvulkan1 vulkan-tools mesa-vulkan-drivers
  ```
  On NVIDIA hosts, the proprietary driver provides its own ICD — install `nvidia-driver-*` from the Ubuntu archive (or the upstream `.run` installer). Verify with `vulkaninfo --summary`.
- Windowing/input libraries (usually already present on a desktop install): `libxkbcommon0`, `libwayland-client0`, `libxcb1`.

### Build from source

```sh
sudo apt-get install -y build-essential pkg-config clang libclang-dev \
  libx11-dev libxcb1-dev libxcb-render0-dev libxcb-shape0-dev libxcb-xfixes0-dev \
  libxkbcommon-dev libwayland-dev libssl-dev \
  libvulkan1 vulkan-tools mesa-vulkan-drivers
export LIBCLANG_PATH=/usr/lib/x86_64-linux-gnu   # r2r's bindgen step needs this
source /opt/ros/jazzy/setup.bash
cargo build --release
```

The binary lands at `target/release/app`. Toolchain version is pinned in [rust-toolchain.toml](rust-toolchain.toml); [rustup](https://rustup.rs) picks it up automatically.

### pixi (any Linux distro, no Docker)

[pixi](https://pixi.sh) pulls ROS from [RoboStack](https://robostack.github.io) plus the Rust toolchain, clang and windowing libs into `.pixi/`, so it works on Fedora, Arch, etc. and uses the host GPU driver directly.

```sh
pixi run mock                 # Jazzy (default env), mock scene
pixi run run --config configs/default.toml
pixi run -e humble build      # Humble
pixi run package              # conda package -> target/conda-output/
```

### Dev container

If your host doesn't have ROS2 Jazzy (e.g. you're on Fedora, Arch, or a non-24.04 Ubuntu), use the bundled dev container — it ships Ubuntu 24.04 + Jazzy + the `r2r` build deps + the Vulkan loader, all pre-installed.

```sh
# VS Code / Cursor:
#   1. Install the "Dev Containers" extension.
#   2. Open the repo folder, then "Reopen in Container".
```

NVIDIA GPU passthrough requires [`nvidia-container-toolkit`](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html) on the host. The container ships an NVIDIA Vulkan ICD manifest that activates automatically when the toolkit bind-mounts the driver libs; on non-NVIDIA hosts it falls back to Mesa.

See [.devcontainer/Dockerfile](.devcontainer/Dockerfile) for the exact image — it's also a good reference if you want to build your own container.

#### Window icon during dev

The `.deb` installs a desktop entry + icon system-wide, so a packaged install shows the fastviz icon automatically. A dev build (`cargo run`, including from the dev container) does not — and on Wayland the icon is resolved by the **host** compositor from a matching `.desktop` file, so installing it inside the container has no effect. Run this once on the **host** to get the same icon:

```sh
./icons/install-desktop.sh
```

It drops the same `fastviz.desktop` + icon into `~/.local/share`, matching the window's `app_id` (`fastviz`). On an X11/XWayland session the icon already works without this, since it's sent over the wire by the app itself.

### Releasing

Bump `version` under `[workspace.package]` in the root `Cargo.toml` (and run `cargo update -w` so `Cargo.lock` matches), then push to `master`. Once CI passes, the `auto-tag` workflow creates the `v<version>` tag and runs the release build, which publishes the tarballs and `.deb`s. Pushing a `v*` tag by hand also still works.

## Workspace layout

| crate           | role                                                       |
| --------------- | ---------------------------------------------------------- |
| `app`           | binary: window, event loop, egui shell, CLI                |
| `renderer`      | wgpu pipelines, render passes, camera                      |
| `scene`         | scene graph, scene primitives, dirty tracking              |
| `ros_node`     | r2r executor on a dedicated thread; per-message subscribers, TF tree, URDF loader, polled topic discovery |
| `mock_injector` | dev-only test harness that populates the scene without ROS2 |

## Status

Milestone 0.5 is complete: TF, OccupancyGrid, costmap overlays, PoseStamped, PoseArray, Path, LaserScan, PointCloud2, URDF + JointState with STL/OBJ/DAE meshes, `visualization_msgs/Marker(Array)`, and TOML config with polled wildcard discovery + per-topic QoS. See [ros2_visualizer_project_plan.md](ros2_visualizer_project_plan.md) for the full plan and per-step build guide.
