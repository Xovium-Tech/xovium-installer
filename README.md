# Xovium Installer

[![CI](https://github.com/Xovium-Tech/xovium-installer/actions/workflows/ci.yml/badge.svg)](https://github.com/Xovium-Tech/xovium-installer/actions/workflows/ci.yml)
[![Latest release](https://img.shields.io/github/v/release/Xovium-Tech/xovium-installer)](https://github.com/Xovium-Tech/xovium-installer/releases/latest)

Set up PX4 or ArduPilot SITL, simulators, shared models and worlds, QGroundControl, MAVLink Router and ROS 2 in one workspace on Ubuntu 24.04 x86-64. The desktop wizard downloads and builds the components you select. Releases contain source code; the installer builds its interface on first run.

## Supported versions

| Component | Supported target |
| --- | --- |
| Operating system | Ubuntu 24.04, x86-64 |
| ArduPilot SITL | **4.6.3** with native dynamics, Gazebo Harmonic or Gazebo Jetty |
| ROS 2 | **Jazzy** with MAVROS and MAVLink Router |
| PX4 SITL | **1.15.0–1.15.4**, **1.16.0–1.16.2**, **1.17.0**; default **1.16.0** |
| Gazebo Harmonic | All PX4 versions listed above |
| Gazebo Jetty | PX4 1.16.x with the installer compatibility adapter; 1.17.0 natively |
| Xovium Sim | RC Cessna with PX4 1.16.x and Dynamic Terrain in C++20. Headless or Unreal Engine 5.6 viewer |
| Lightweight simulation | PX4's built-in airplane physics (SIH), or Xovium's native rover ground physics; optional Isaac viewer |
| FlightGear | PX4 bridge, Ubuntu 2020.3 data and a private 2020.3.18 renderer for Cessna video |
| Unreal Engine | 5.6.1, from a user-supplied Epic Linux ZIP |
| Isaac Sim | NVIDIA Isaac Sim with Xovium's native PhysX/PX4 bridge; see [known limitations](#known-limitations) |
| QGroundControl | 5.0.6, 5.0.7, **5.0.8**; default **5.0.8** |

The installer supports software in the loop (SITL). Model sensors and plugins are edited in Xovium Model Editor. Simulator and autopilot support depends on the selected runtime.

## 1. Dependencies

Use Ubuntu 24.04 x86-64 with Python 3.12, an internet connection and a user account with sudo access. Run the installer as your normal user.

The GUI and model editor need a C++17 compiler, CMake 3.22 or newer, Git, pkg-config, X11/OpenGL development packages, Assimp, libpng, tinyxml2, libarchive, Zenity and xdg-utils. The bootstrap lists and installs missing packages. GUI dependencies are downloaded at pinned revisions.

Simulator dependencies are installed for the selected components. Isaac Sim requires an NVIDIA RTX GPU and acceptance of NVIDIA's license. Unreal Engine requires the Linux ZIP downloaded from Epic. The wizard shows each simulator's hardware and disk requirements before installation.

## 2. Get the source and build

```bash
git clone --recurse-submodules https://github.com/Xovium-Tech/xovium-installer.git
cd xovium-installer
./install.sh --build-only
```

The [model editor](https://github.com/Xovium-Tech/xovium-model-editor) is a pinned Git submodule at `tools/xovium-model-editor`; GitHub displays that folder as a repository link. For an existing clone, run `git submodule update --init --recursive`. A plain clone is also supported: starting the installer initializes the missing editor submodule.

You can also download a source archive from [Releases](https://github.com/Xovium-Tech/xovium-installer/releases), extract it and run the same build command in that folder. GitHub archives omit submodule contents, so the bootstrap fetches the exact editor revision recorded in `backend/editor-source.json`. The interface is built at `.build/cmake/xovium-installer`.

## 3. Use

Open the wizard:

```bash
./install.sh
```

1. Select [ArduPilot](#ardupilot-sitl) or PX4. The default PX4 version is **1.16.0**.
2. Choose your simulators. For [Xovium Sim](#xovium-sim), open its own tab and go directly to review. For PX4, the **Recommended** tab contains Gazebo and Unreal Engine. Add QGroundControl, MAVLink Router or ROS 2 in **Shared tools**.
3. Choose the world and default model for your autopilot.
4. On **Sensors**, inspect the Cessna and rover cards. Each lists the sensors and plugins attached to that model. **Change model** opens it in the editor; save and close the editor to refresh the card.
5. Review the installation folder and disk requirements, then click **Start downloading**.

The default installation folder is `xovium`, beside the installer folder. You can change it in the wizard. Before installation, edited models are staged in the installer kit for that installation folder; choose the destination before editing models. For PX4, untouched models come from the selected release, with front and bottom RGB cameras added to the default Cessna. After installation, **Change model** opens the installed `.xovmodel` directly. Rerunning the installer reuses completed components; unchecking a component does not uninstall it.

From the installer folder, launch the simulator menu:

```bash
XOVIUM_PREFIX=$(./install.sh --cli --print-prefix)
"$XOVIUM_PREFIX/scripts/run.sh"
```

Xovium Sim uses the RC Cessna and prompts for the display mode. For the other simulators, choose a model for that session. Enter keeps the installed default and `q` cancels. For PX4 the menu includes Cessna, rover, and your `.xovmodel` files from `shared/models`. Gazebo also lists installed PX4 models with matching airframes and a local SDF model. A standalone Fuel link such as PX4 1.16.0's `spacecraft_2d` needs a local model before it can appear.

Or choose both directly:

```bash
"$XOVIUM_PREFIX/scripts/run.sh" gazebo-harmonic --model cessna --qgc
"$XOVIUM_PREFIX/scripts/run.sh" sih --model rover --no-qgc
"$XOVIUM_PREFIX/scripts/run.sh" isaac --list-models
```

`--model MODEL_KEY` skips the model prompt. Without a terminal, the launcher uses the installed default unless `--model` is supplied. Session choices leave the saved installation settings unchanged.

FlightGear uses the shared world's starting position for the Cessna unless
you supply a location in `FG_ARGS_EX` or `FG_ARGS_ADD`. The launcher also
supports a pre-extracted Ubuntu FlightGear distribution with its data and
libraries in `tools/flightgear/usr` when `fgfs` is unavailable on the system.

### Xovium Sim

Choose **SITL → PX4 1.16.x → Xovium Sim** in the wizard. Headless is included.
Select **Include the Unreal Engine 5.6 viewer** for a graphical session, then
**Review Xovium Sim** and **Install Xovium Sim**. This tab has a separate plan.
It reuses the installed PX4 lockstep build or builds PX4 on first install.
It preserves the other simulators, the active Gazebo backend and saved world
and model choices. The CLI flags are separate from `--all` and `--unreal-engine`.

To install and fly without a display or graphics engine, run these commands
from the installer directory.

```bash
./install.sh --xovium-sim
XOVIUM_PREFIX=$(./install.sh --print-prefix)
"$XOVIUM_PREFIX/scripts/run.sh" xovium-sim --headless --takeoff --seconds 75
```

For the optional viewer, run `./install.sh --xovium-sim-unreal` if the workspace
already has UE 5.6. For a new installation, supply the official Linux ZIP from
Epic. This command includes the core and builds the separate `XoviumView` project.

```bash
./install.sh --xovium-sim-unreal /path/to/Linux_Unreal_Engine_5.6.1.zip
XOVIUM_PREFIX=$(./install.sh --print-prefix)
"$XOVIUM_PREFIX/scripts/run.sh" xovium-sim --unreal --takeoff
```

Select **10** in the interactive menu or use `scripts/xovium-sim/run.sh`.
A noninteractive session defaults to headless. PX4 starts disarmed unless
`--takeoff` requests a takeoff after the position estimate is valid.
Press Ctrl+C to stop the session. Use `--qgc` for a local installed QGroundControl
with direct UDP telemetry. Xovium Sim skips the shared ROS and router defaults.
Add `--dry-run` to preview an install or a launch. For flight history, pass
`--csv flight.csv` with a new filename. The launcher prints the session log
directory, and `xovium-sim.log` points to the detailed PX4, core and viewer logs.

If the PX4 connection drops, the core pauses the simulation clock and the
launcher restarts its own SITL process. If PX4 restarts disarmed during an
armed flight, the aircraft stays in `PX4 HOLD airborne` until PX4 sends armed
controls. The launcher never rearms PX4 or repeats a takeoff request.
See the [numerical regression report](https://github.com/Xovium-Tech/xovium-sim/tree/main/docs/physics)
for test conditions and the limits of the Cessna model.

The C++ core handles flight dynamics and terrain contact in both modes.
It reads the origin and tile sources from `shared/worlds/dynamic_terrain/terrain.json`.
Missing elevations download during flight. Only the Unreal modes request satellite
imagery. Providers receive the requested tile coordinates. The shared tile cache
is read-only for Xovium Sim. New tiles go to `cache/xovium-sim/terrain`.
Use `--terrain-offline` for a previously cached area. Missing required elevation
data stops the session so the aircraft cannot fly through an invented flat surface.

Both modes fetch [xovium-sim](https://github.com/Xovium-Tech/xovium-sim) and
[dynamic-terrain-headless](https://github.com/Xovium-Tech/dynamic-terrain-headless)
directly from GitHub over HTTPS. The first install needs network access.
[sources.json](backend/assets/xovium-sim/sources.json) pins the full Git commits.
The installer caches each revision in `$XOVIUM_PREFIX/cache/xovium-sim/sources/`
so a repair can reuse both sources offline. Use `./install.sh --xovium-sim --dry-run`
to inspect the pins without downloading anything.

Maintainers can run `python3 -B tools/sync_xovium_sim.py --check` to compare
the pins with both GitHub `main` branches. Omit `--check` to update the pins.
Review and commit `sources.json` after testing both modes.

### ArduPilot SITL

Select **ArduPilot 4.6.3** on the Autopilot page. Native SITL includes ArduPlane,
Rover and ArduCopter. Check **Gazebo Harmonic** or **Gazebo Jetty** to add
external physics and a 3D view. You can install both. Choose **ROS 2 Jazzy
(MAVROS)** under **Shared tools** for simultaneous ROS 2 and MAVLink telemetry.

For a native installation, run `./install.sh --cli --ardupilot`. This example
also installs the Harmonic plugin and ROS 2.

```bash
./install.sh --cli --ardupilot --ardupilot-model cessna --gazebo-harmonic --ros
XOVIUM_PREFIX=$(./install.sh --cli --print-prefix)
"$XOVIUM_PREFIX/scripts/run.sh" ardupilot --list-models
"$XOVIUM_PREFIX/scripts/run.sh" ardupilot --model rover --headless
"$XOVIUM_PREFIX/scripts/run.sh" ardupilot-gazebo-harmonic --model cessna
```

Stop a session with Ctrl+C before starting another. Use `--gazebo-jetty` at
install time for `ardupilot-gazebo-jetty`. Select `cessna`, `rover` or `iris`
as the default or override it with `--model` for one run. Install PX4 and
ArduPilot in separate passes in the same workspace. Each keeps its own
simulator and default vehicle choices.

- On **Worlds**, choose the installation folder and click **Edit world**.
  Set latitude, longitude, elevation and starting heading for both native and
  Gazebo sessions. Gazebo also loads the edited scene and physics settings.
  The installer stages edits until it creates `shared/worlds/sitl/world.sdf`.
  To reopen the installed world directly, use
  `"$XOVIUM_PREFIX/tools/xovium-model-editor/run.sh" --world "$XOVIUM_PREFIX/shared/worlds/sitl/world.sdf"`.
- On **Sensors**, click **Change model** for the Cessna or R1 rover. In
  **Vehicle settings**, set the MAVLink system ID and choose an enabled IMU
  for Gazebo. The ID defaults to 1. Save and close the editor. Each Gazebo
  run exports a private copy under `runtime/sessions` and connects the
  supported joints and IMU to the ArduPilot JSON plugin. Keep the starter
  joint names. The exporter rotates the selected IMU into ArduPilot's
  forward-right-down axes in the session copy. Keep the starter IMU aligned
  with the airframe in the editor. Iris uses the upstream ArduPilot Gazebo model.
- Native SITL uses ArduPilot's built-in plane, skid-steer and quad-X dynamics.
  Meshes and scene objects affect Gazebo. Vehicle parameters persist separately
  under `runtime/ardupilot` for each model and simulator. Use one local instance
  at a time. Gazebo uses UDP 9002 for the physics link.
- Native SITL sessions start with magnetic declination from the
  selected home coordinates. Automatic compass correction stays enabled.
  Gazebo Cessna uses the elevator's full travel with pitch and landing defaults
  tuned for the supplied model. Gazebo Iris defaults to standard landing
  because it lacks an IR-LOCK sensor. Its simulated sonar measures height
  above the launch surface so terrain tiles from QGroundControl cannot
  block takeoff at an edited elevation. Its battery current is estimated
  from the four motor outputs. Gazebo R1 uses steering rate gains
  tuned for its skid-steer wheel spacing. Saved parameters take precedence.
- Direct MAVLink uses loopback UDP 14550. Set `XOVIUM_AP_GCS_PORT` to change it
  for a session without the router. With the router enabled, ArduPilot sends
  to the configured router input. Add `--qgc` at install time for QGroundControl.
  Close any running QGroundControl before changing links. For example, run
  `XOVIUM_AP_GCS_PORT=14660 ./scripts/run.sh ardupilot-gazebo-harmonic --model iris --no-router --qgc`
  to start both ends on UDP 14660. The managed launcher uses temporary AppImage
  extraction if FUSE is unavailable or the system blocks privilege escalation.
- QGroundControl 5.0.8 drops fractional degrees on the compass. For example,
  a 44.99° reading displays as 44° on a runway set to 45°. Compare the
  MAVLink heading with the Gazebo heading across the 359° to 0° boundary.

See the upstream [SITL guide](https://ardupilot.org/dev/docs/using-sitl-for-ardupilot-testing.html)
and [Gazebo integration](https://ardupilot.org/dev/docs/sitl-with-gazebo.html).

### Fly-through clouds

On **Simulators**, select **Fly-through clouds** and set the base and
thickness in metres. **Balanced** is the default. **Lite** reduces the
rendering cost in Gazebo and Unreal. For an existing installation, close
running sessions and choose **Review clouds only** → **Update clouds**.
This keeps the installed autopilots, bridges, models and worlds.

The [cloud plugin](https://github.com/Xovium-Tech/xovium-clouds-plugin) is
private and opt-in, including with `--all`. A new installation only needs
access when you enable clouds. The installer uses a sibling Git checkout
named `xovium-clouds-plugin` or fetches the pinned commit with your existing
GitHub HTTPS access. To use a different local checkout, set
`XOVIUM_CLOUDS_SOURCE` to its absolute path. It must contain the commit
pinned in [clouds.py](backend/xovium/clouds.py). Local edits stay in that
checkout. The managed installation caches the pinned revision for repairs.

```bash
# New installation with both Gazebo renderers and Jetty active for PX4
./install.sh --cli --gazebo-harmonic --gazebo-jetty --gazebo-backend jetty --clouds

# Existing installation, using only the installed simulator targets
./install.sh --clouds --dry-run
./install.sh --clouds --cloud-quality lite --cloud-base 320 --cloud-height 360
./install.sh --no-clouds
```

The setting applies across the workspace. Changing a cloud setting alone
enables clouds and reuses up-to-date renderers. Base is 1–30000 m above the
world origin and thickness is 20–5000 m. Disabling clouds keeps the files.
Use `XOVIUM_CLOUDS=0` or `XOVIUM_CLOUDS=1` for one run after installation.
`XOVIUM_CLOUD_BASE`, `XOVIUM_CLOUD_HEIGHT` and `XOVIUM_CLOUD_QUALITY`
override the saved values for that run.

```bash
XOVIUM_PREFIX=$(./install.sh --print-prefix)
XOVIUM_CLOUDS=1 XOVIUM_CLOUD_QUALITY=lite "$XOVIUM_PREFIX/scripts/run.sh" gazebo-jetty --model cessna
```

Gazebo Harmonic and Jetty each get a matching server and GUI plugin.
PX4 and ArduPilot launch with a session-local cloud world. Isaac Sim
and the optional SIH viewer use a generated USD layer, FlightGear uses
its native 3D weather, and Unreal builds the cloud module with the project.
Physics-only SIH and native ArduPilot SITL have no cloud view.

### Gazebo Real GPS

Select **Gazebo Real GPS** under **Simulators** after selecting Harmonic or
Jetty. **Stock GPS** is the default. PX4 and ArduPilot remember their settings
separately. The installer builds [Real GPS v0.2.1](https://github.com/Xovium-Tech/gz-real-gps-plugin/tree/v0.2.1)
for each selected Gazebo version from a sibling `gz-real-gps-plugin` Git
checkout containing the release tag or from GitHub.

```bash
./install.sh --cli --px4 1.16.0 --gazebo-jetty --gazebo-real-gps normal
./install.sh --cli --gazebo-real-gps poor             # Update installed PX4 Gazebo sessions
./install.sh --cli --no-gazebo-real-gps               # Restore stock PX4 Gazebo GPS
./install.sh --cli --ardupilot --gazebo-harmonic --gazebo-real-gps normal
./install.sh --cli --ardupilot --no-gazebo-real-gps
```

The receiver uses a synthetic constellation. Choose `excellent`, `normal` or
`poor` for reception quality, `denied` to publish no fix and zero satellites,
`none` for a disconnected receiver, or `spoofing` for simulated position errors.
`off` restores the stock sensor. The installer replaces the receiver in the
generated model and leaves your original model intact.

On PX4 1.16.x, the upstream adapter backs up the Gazebo bridge source, checks
compatibility and rebuilds PX4 to forward fix, accuracy and satellite data.
Switching back to stock GPS keeps the adapter installed in pass-through mode.
Other PX4 releases use stock GPS. ArduPilot publishes Real GPS data on the
Gazebo NavSat topic only. Its SITL estimator and MAVLink telemetry continue
to use ArduPilot's own GPS simulation.

### Choose the Gazebo camera for PX4

Open **Simulators → Recommended → Gazebo camera** after selecting Jetty or Harmonic. **Enhanced** is the default. **Realistic** adds optical blur, rolling shutter, mount shake and vibration to the encoded RGB video. Check **Rain on camera cover** to start with 64 deposits per cover and 12 mm/h of rain. Subsequent collection depends on motion and orientation. These settings leave world weather and Gazebo image topics unchanged.

The selection applies to all installed PX4 Gazebo versions. The installer remembers it across repairs, launcher refreshes and shared model conversions. Realistic uses the private `gz-gstreamer-realistic-camera-plugin` at `v0.4.0`. Place a Git clone containing that tag next to the installer folder, or configure Git with HTTPS read access to the repository. Enhanced needs no private access.

Preview a new installation or a change to an existing one from the terminal. Use `enhanced`, `realistic` or `realistic-rain` and remove `--dry-run` to apply the installation plan.

```bash
./install.sh --cli --gazebo-jetty --gazebo-camera realistic-rain --dry-run
./install.sh --cli --gazebo-harmonic --gazebo-camera realistic --dry-run
./install.sh --cli --gazebo-camera enhanced --dry-run  # existing Gazebo installation
```

### Default plane cameras for PX4

The shared Cessna includes `camera_front` and `camera_down`, each with 1280×960 pixels, 30 Hz, a 1.74 radian horizontal field of view, and a 6000 m far clip. They attach directly to `base_link`, without changing the plane's mass, geometry or collisions. Front is 0.85 m forward and 0.15 m above the origin, with a 0.1 m near clip. Bottom is 0.10 m below the origin and points downward; its 0.01 m near clip keeps ground visible while parked. Edit their mounts and optics in **Sensors → Change model**. Upgrades add these defaults to untouched Cessna bundles; edited bundles are preserved.

| Simulator | Access |
| --- | --- |
| Gazebo Harmonic / Jetty | Both cameras stream RTP/H.264 over UDP **5600** (front) and **5601** (bottom). Both plugins work with static and dynamic terrain. |
| Isaac | Both authored cameras are discovered by the native camera extension and stream to **5600 / 5601**. Existing camera-host overrides remain available. |
| SIH with Isaac viewer | `--camera front` or `--camera bottom`; `onboard` remains an alias for front. RTP is also available when the native Isaac camera component is installed; `--no-camera` disables streaming. Physics-only SIH has no renderer. |
| Unreal | `--camera front` or `--camera bottom`, or keys **1** (chase), **2** (front), **3** (bottom). Authored views retain their field of view and aspect ratio. These are player views, without an RTP sender. |
| FlightGear | Cessna streams both GT-compatible views over local RTP/H.264 on UDP **5606** (front) and **5604** (bottom). `--camera front`, `--camera bottom` and `--camera chase` select the interactive window only. |

Pass simulator options after `--`, for example:

```bash
"$XOVIUM_PREFIX/scripts/run.sh" unreal-engine --model cessna -- --camera bottom
"$XOVIUM_PREFIX/scripts/run.sh" flightgear --model cessna -- --camera front
"$XOVIUM_PREFIX/scripts/run.sh" sih --model cessna -- --camera bottom
```

For Gazebo, camera terrain is rendered in the server's Sensors scene. A missing terrain surface in the GUI scene does not indicate missing camera terrain. A camera-less model does not start that rendering scene. Use the shared Cessna above; native camera-equipped PX4 models also receive compatible streaming metadata. Custom legacy `GstCameraSystem` world settings require migration to each sensor's `GstPlaneCameraSystem` settings; the installer stops rather than discarding those explicit settings.

The wizard offers **Baylands** or **dynamic_terrain**, and **Cessna**, **rover**, or **your own model**. Each choice supplies the default for every installed simulator, including simulators retained from an earlier installation. PX4's simulator-specific bundled assets remain available in its source tree. Telemetry ports can be changed under MAVLink Router → Advanced.

### FlightGear Cessna video

The FlightGear installer builds a private FlightGear and SimGear 2020.3.18 renderer with the GT 22 aircraft cameras. It uses the installed 2020.3 scenery data. On an existing Xovium installation, stop FlightGear and run `./install.sh --refresh-flightgear-cameras` from the installer directory to update just this component. The first build downloads and verifies both source archives. Subsequent builds reuse the cache. No separate GT installation is required.

Launch the Cessna with PX4. FlightGear needs an OpenGL display and renders both video feeds offscreen while its main window is open.

```bash
XOVIUM_PREFIX=$(./install.sh --print-prefix)
"$XOVIUM_PREFIX/scripts/run.sh" flightgear --model cessna
```

In separate terminals, run either or both previews from the installer directory. Use one receiver per port. Close the corresponding preview before connecting GT to that port.

```bash
"$(./install.sh --print-prefix)/scripts/flightgear/view-camera.sh" front
"$(./install.sh --print-prefix)/scripts/flightgear/view-camera.sh" bottom
```

Each stream targets 1920×1080 at 30 fps and 12 Mbit/s, RTP payload 96 on `127.0.0.1`. The GT mounts and optics in `simulation/flightgear/cameras/cameras.xml` are independent of shared model camera settings. The cameras follow the aircraft, with the bottom camera pitched down 90°. Changing the main view or zoom preserves their pose and field of view. The renderer shares fog and lighting, so colours can change slightly. Append `-- --no-camera-streams` to the launch command to use standard FlightGear without the two feeds.

FlightGear runs the Cessna's Rascal YASim dynamics at 500 Hz by default, including airborne starts. The PX4 input and output sockets stay at 100 Hz. Both camera streams target 30 fps. To start at 1600 ft above mean sea level and 36 kt, use an area with terrain below that altitude.

```bash
FG_ARGS_ADD="--in-air --altitude=1600 --vc=36 --heading=0" \
  "$XOVIUM_PREFIX/scripts/run.sh" flightgear --model cessna
```

### Unreal buildings and LiDAR

Select **Unreal Engine 5** under **Simulators**, then **Worlds → Dynamic terrain → Buildings and LiDAR**. The checkbox starts off. Choose one of the three locations below.

If Unreal and Dynamic terrain are already installed, click **Review Unreal only → Update Unreal**. This rebuilds the Unreal integration and keeps your installed vehicle, shared scripts and other simulators. It ignores other pending wizard selections. Close the simulator and editor before applying the change. To turn the layer off, clear the checkbox and use the same buttons.

For a new installation or to apply other wizard selections too, click **Continue** and review the full plan. Existing installations can reuse their Unreal Engine without selecting the ZIP again.

| Choice | What Unreal loads |
|---|---|
| Zurich test area | Irchelpark at 47.397742, 8.545594. Sets Unreal and its PX4 home to Zürich without changing other simulators or editing the shared terrain file. Includes measured airborne LiDAR, aerial colour and buildings. |
| Shared location · worldwide buildings | Uses the shared origin and imagery. Streams Overture buildings, roads, raised bridges and satellite-derived trees and bushes. The survey view samples building surfaces. |
| Shared location · Swiss LiDAR | Uses Swiss imagery and available COPC LiDAR. Satellite estimates fill vegetation gaps, including areas with only zipped LAS. If the starting crop is incomplete, the editor preview uses building samples. |

To preview the Unreal-only update from this installer folder, run `./install.sh --refresh-unreal --unreal-scene zurich --dry-run`. Omit `--dry-run` to apply it. The choices are `zurich`, `worldwide`, `swiss` and `off`.

Start with `./scripts/run.sh unreal-engine` in the installation. Buildings and LiDAR follow the same vehicle as Dynamic Terrain. The installer prepares a 400 m starting cell and a survey for the editor. In flight, Unreal loads new cells as you move, prefetches along your direction of travel and removes distant cells. There is no fixed route boundary at the starting cell.

The level of detail changes automatically as you fly. The outer layer follows Dynamic Terrain's effective near radius of 1–15 km, about **2.48 km** for the Zürich preset. It covers the cells at the edge of that radius and skips the separate planetary backdrop.

At normal simulation speed, the main view targets 62.5 Hz, one draw every four steps on a 250 Hz flight. When the flight clock falls behind, Unreal can temporarily space those draws up to eight steps apart (31.25 Hz) and then return gradually to the target. Physics, PX4 messages, camera and LiDAR schedules, image resolution, materials and scenery budgets stay the same. A screenshot forces a draw and resets the interval.

Enter `xov.Scene.AdaptiveView 0` in the Unreal console to keep a fixed interval or `xov.Scene.AdaptiveView 1` to restore automatic timing. Use `xov.Scene.ViewHz 0` to draw every step or `xov.Scene.ViewHz 62.5` to restore the default target. Intervals round to whole physics steps. The Unreal log reports interval changes under `Flight viewport`. Actual performance depends on the hardware and network.

For a 1080p offscreen flight, run this from the installation directory. Unreal may otherwise limit the render size to the virtual desktop. The command keeps the screen percentage at 100 and disables dynamic resolution for this run.

```bash
./scripts/run.sh unreal-engine -- --offscreen -- -windowed -ForceRes -ResX=1920 -ResY=1080 \
  '-ExecCmds=r.ScreenPercentage 100,r.DynamicRes.OperationMode 0,r.ScreenPercentage,r.SetRes'
```

Check the final `r.SetRes` value in the Unreal log for `1920x1080w` and verify the dimensions of any captured image. This command uses your normal scenery cache. For a cold test, use separate empty directories for both the Dynamic Terrain cache and the scene worker, and omit the prepared origin assets.

| Layer | Close to the aircraft | Farther away |
|---|---|---|
| Buildings | A rolling 5 × 5 grid of detailed 400 m cells. Collision starts when Unreal finishes preparing each mesh. | Simplified boxes use footprint orientation and estimated height. They have no collision. |
| Vegetation | A rolling 3 × 3 grid of point clouds. The nearest cells use up to 240,000 points each and their neighbours use up to 54,000 each. | Simplified crowns use Swiss LiDAR where available in Swiss modes and satellite heights elsewhere. |
| Roads and bridges | A rolling 5 × 5 grid of 400 m cells. Raised decks, ramps, parapets and piers have collision. Ground strips are visual overlays. | Roads beyond that grid appear in the terrain image. |
| Aerial photos | The centre 3 × 3 grid uses 1024 × 1024 images for roofs and ground. | The surrounding 16 cells use 256 × 256 images. Beyond them the terrain uses its own imagery. |

The worker reserves capacity for nearby cells while multiple distant cells load. It shares elevation pages and building footprints between layers and can fetch aerial photos before road and building geometry arrives. It leaves a margin of overlap for turns and cell crossings. Detailed buildings keep their whole footprints across cell boundaries. The distant layers are visual only and do not change the F4 sensor. New areas need an internet connection. If you fly faster than the downloads, terrain and PX4 continue while the worker retries. The Zürich origin is on a slope where a disarmed aircraft may roll.

Flight uses generated walls, windows, shutters and entrances. Overture building type, floor count, colours and roof shape guide the appearance where available. These details are approximations. Building collision stays on the original mesh.

In Swiss scenes, [SWISSIMAGE aerial photography](https://www.swisstopo.admin.ch/en/orthoimage-swissimage-10) ©swisstopo covers roofs and nearby ground as you fly. The same image serves both surfaces. A separate worker loads the images, so buildings can appear first with generated roofs. A full grid uses about 53 MiB of texture data including mipmaps once the level changes finish. Trees, angled photos and changes since capture can affect alignment.

Worldwide scenes use generated roofs by default. To use your own imagery anywhere, launch with `XOVIUM_ROOF_GEOTIFF=/absolute/path/to/imagery.tif ./scripts/run.sh unreal-engine` from the installation. Use a georeferenced 8-bit RGB GeoTIFF. Outside that file the simulator uses generated roofs and the ordinary terrain layer. No API key, account or access token is required for these textures.

Roads use [Overture transportation segments](https://docs.overturemaps.org/schema/reference/transportation/segment/). Only mapped bridge portions receive spans. The worker omits tunnels, joins approaches across cells and uses road levels to order crossings. It fits Swiss class 17 bridge returns when usable. Other heights come from bank terrain, slope limits and estimated separation at crossings. These adjusted heights are for simulation and cannot establish actual clearance. The decks use available aerial or local photography, then terrain imagery or a generated road surface. The original ground image can still contain the photographed bridge.

The flight cache keeps a `north_east.roads.json` file for each road cell. It contains segment IDs, widths, east/north centreline coordinates and corresponding up values in metres relative to the terrain origin. The `elevation` field identifies terrain, approach, estimated or LiDAR-fitted profiles. These values include the simulator's grade adjustments.

At a mapped Y junction, the two branches share a surface until they diverge. The worker keeps barriers and supports out of that shared area. The `split_intervals` field counts the joined sections in each profile.

Use the Unreal console during flight to change the point display. This is separate from the F4 LiDAR sensor. Point clouds are visual only. Detailed buildings and elevated road structures provide collision in every mode.

| Command | Display |
|---|---|
| `xov.Scene.Points 0` | Buildings and roads. Pauses new point requests. |
| `xov.Scene.Points 1` | Default. Trees and bushes with buildings and roads. |
| `xov.Scene.Points 2` | All sampled classes from the Swiss survey, or synthetic building surface points worldwide. Up to 240,000 points per cell. This uses more GPU time. |

In Swiss modes the renderer compares vegetation returns with nearby ground to locate tall crowns and low shrubs. Worldwide and in Swiss coverage gaps, [WRI and Meta canopy heights](https://registry.opendata.aws/dataforgood-fb-forests/) guide generated tree points. [ESA WorldCover](https://esa-worldcover.org/en/data-access) supplies shrubland, fallback tree cover and Sentinel-2 colour. The worker masks available building footprints and road corridors before generating points. It adds trunk, branch and leaf detail to the flight picture. Locations and colours are approximate. The `.flora.json` files record measured and generated sample counts, including ground samples. The separate `.points` files never receive simulated trees.

Use `./scripts/unreal-engine/editor.sh` to inspect the full-resolution starting survey in **PointCloudView**. Select the cloud in the Outliner and press **F**. The editor keeps a static **Simulation** preview of the origin. Flight starts in an empty level so the streaming plugin can retire the starting cell too.

The public building and survey sources need no account, token or API key. Allow about 3 GiB extra for Python, the initial survey and the flight cache. The worker targets 1 GiB of cached flight data per scene version, keeping active cells and the origin. It stores source tiles, collision meshes, point samples and their metadata under `cache/open-scene/`. New Swiss cells use reduced-resolution COPC returns, coloured by class and aligned to the terrain. Measured points require local Swiss coverage. Outside it, buildings can still load. The worldwide option keeps the shared imagery provider, which defaults to Google. The two Swiss options use SWISSIMAGE. The shared elevation provider must be Terrarium at zoom 10–15.

Keep the original LAS files and `simulation/unreal-engine/open_scene/<scene>/scene.json` for the editor survey, sources and credits. The origin uses LiDAR height estimates when available. Other heights use Overture height, floor count times 3 m, or a 6 m fallback. Each streamed mesh records its individual height sources in a neighbouring `.mesh.json` file. After editing the shared origin, use **Review Unreal only → Update Unreal** again.

### Catapult launch

Select **Simulators → Catapult launch** in the installer. The option starts
off and is saved separately for PX4 and ArduPilot. It applies to the Cessna
and custom models using Cessna physics. Rovers and multicopters are unaffected.

| Autopilot | Supported simulators |
| --- | --- |
| PX4 | Lightweight SIH, SIH with the Isaac viewer, Isaac Sim PhysX, Unreal Engine, FlightGear, Gazebo Harmonic and Jetty |
| ArduPilot | Native ArduPlane SITL, Gazebo Harmonic and Jetty |

Arming the aircraft triggers one forward and upward push per session, even
at zero throttle. The pulse lasts up to 0.5 seconds of simulated time.
Disarming ends it early. Start a new session to launch again. Choose the
flight mode and configure launch detection for your aircraft separately.

```bash
./install.sh --cli --sih-core --catapult       # Install lightweight SIH with launch enabled
./install.sh --cli --catapult                  # Enable for installed PX4 simulators
./install.sh --cli --ardupilot --catapult      # Enable for ArduPilot sessions
./install.sh --cli --no-catapult               # Disable for PX4
./install.sh --cli --ardupilot --no-catapult   # Disable for ArduPilot
```

Gazebo uses [gz-catapult-plugin v0.1.0](https://github.com/Xovium-Tech/gz-catapult-plugin/tree/v0.1.0),
built separately for each selected version. Place a Git checkout with the
release tag in `gz-catapult-plugin` or `gz-catapult` beside the installer,
or give Git read access to the repository. It applies 50 N along the normalized
body direction `1 0 2` (forward, left, up). PX4 sends a 10 Hz heartbeat over
local UDP 14660 → 14560 and adjusts those ports to avoid configured MAVLink
Router ports. ArduPilot uses a dedicated local telemetry output with the
aircraft's system ID. The legacy PX4 flag `--gazebo-catapult` also selects Gazebo.

Other simulators scale the force with aircraft mass using 50 N per 1.5 kg.
The installer adds launch support to the managed SIH and ArduPlane physics
code, the Isaac and Unreal bridges, and a separate [YASim thruster](https://wiki.flightgear.org/YASim#Thruster)
configuration for FlightGear. These installations can run without Gazebo.

### Gazebo battery simulation for PX4

Under **Simulators → Recommended → Gazebo**, select Jetty or Harmonic, check
**Battery simulation (Gazebo only)** below the camera settings and open **Configure battery...**.
The option starts off. The default pack is a fully charged 4S LiPo rated at
5,000 mAh. Each launch starts with the selected charge. The preset applies to
both installed Gazebo versions. PX4 runs one active Gazebo version at a time.

The installer builds [gz-battery-plugin v0.2.0](https://github.com/Xovium-Tech/gz-battery-plugin/tree/v0.2.0)
separately for each Gazebo version. The repository is private. Place a Git
checkout containing that tag in `gz-battery-plugin` or `battery sim` beside the
installer, use your GitHub SSH access, or set `XOVIUM_BATTERY_REPOSITORY` to a
local checkout or Git URL. The installer verifies the release commit.

The Cessna, X500 and other models with Gazebo's velocity-controlled
`MulticopterMotorModel` use the pack. Motor speed and avionics load determine
drain. A protection trip cuts propulsion and reports zero usable charge to PX4.
Rovers and models without compatible motors keep the standard PX4 battery.
You can enable Catapult at the same time.

The CLI accepts `--gazebo-battery` for the default or saved pack. A JSON file
passed with `--battery-config` enables the pack and overrides the defaults.
The dialog displays percentages. JSON uses fractions for charge and efficiency.
Older installations need a one-time PX4 SITL rebuild to handle external
battery readings. Subsequent pack changes reuse the PX4 and Gazebo builds.
Run `./install.sh --cli --gazebo-battery --dry-run` to check the plan.

```bash
cat > pack.json <<'JSON'
{
  "chemistry": "li_ion", "cells": 6, "capacity_mah": 8000, "initial_soc": 0.9,
  "resistance_ohm": 0.03, "cutoff_cell_v": 2.8, "cutoff_delay_s": 0.5,
  "avionics_w": 5, "motor_efficiency": 0.8, "motor_reference_voltage_v": 0,
  "max_current_a": 0, "overcurrent_delay_s": 0, "ocv_curve": ""
}
JSON
./install.sh --cli --gazebo-harmonic --battery-config pack.json
XOVIUM_PREFIX=$(./install.sh --cli --print-prefix)
"$XOVIUM_PREFIX/scripts/run.sh" gazebo-harmonic --model x500 --headless
```

Use 1–10 cells and `lipo` or `li_ion` chemistry. A zero current limit, motor
reference voltage or cutoff voltage disables that limit. Leave the resting
voltage curve blank for the chemistry default, or enter pairs of charge fraction
and volts per cell such as `0 2.8, 0.5 3.7, 1 4.2`. Charge must increase from
0 to 1 and voltage must stay level or rise, up to 4.2 V.

The session forwards Gazebo's battery state as MAVLink `BATTERY_STATUS` to
local PX4. It reserves a dedicated pair of UDP ports starting at 14760, skipping
configured router, ROS and Catapult ports. No router or QGroundControl is
required. Check `listener battery_status` in the PX4 console and the `[battery]`
entries in the session's `px4-gazebo.log`. PX4's built-in battery simulator is
skipped only in that session. Clearing the checkbox and applying the selection
or running `./install.sh --cli --no-gazebo-battery` restores the stock behavior
and keeps the installed plugin and pack settings for reuse.

#### Battery readings in QGroundControl

Xovium's QGroundControl 5 Fly View shows **Voltage** (V), **Current** (A)
and **Remaining** (%) in the bottom-right telemetry bar when the vehicle
reports its first battery. The percentage is the charge left in the pack.
PX4 leaves predicted flight time and temperature blank when they are unknown.
This keeps the return-to-launch check from interpreting missing endurance
as an empty pack.

New multirotor, fixed-wing, VTOL and rover layouts include the battery row.
Xovium preserves saved layouts for each vehicle class. To add the readings
to a customized grid, edit the Fly View telemetry bar and select **Battery0**
with **Voltage**, **Current** and **PercentRemaining**. These defaults apply
only to QGroundControl launched through Xovium.

To update an existing installation with the plugin enabled, rerun the
installer or use `./install.sh --cli --refresh-launchers`. Restart Xovium's
QGroundControl if it was open during the update.

### ROS 2 and MAVLink

Select **ROS 2 Jazzy (MAVROS)** under **Simulators → Shared tools**. The installer
also selects MAVLink Router. You can add the bridge to an existing SITL workspace
with `./install.sh --cli --ros`. On Ubuntu 24.04 this installs
[ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
and [MAVROS](https://github.com/mavlink/mavros/tree/ros2/mavros) from apt.
If needed, the installer registers the official ROS 2 repository using a
checksum-verified `ros2-apt-source` package. The verified GeographicLib EGM96
grid stays under `tools/ros/geoids` in your installation.
If you have already staged the full Jazzy and MAVROS packages and their
dependencies under `tools/ros/sysroot`, the installer reuses that tree.
The setup script below selects the same ROS environment as the launcher.

```bash
./install.sh --cli --sih-core --ros
XOVIUM_PREFIX=$(./install.sh --cli --print-prefix)
"$XOVIUM_PREFIX/scripts/run.sh" sih --model cessna --headless --ros
```

Open another terminal to read telemetry. Use the same `ROS_DOMAIN_ID` in
both terminals if you set one.

```bash
XOVIUM_PREFIX=$(./install.sh --cli --print-prefix)
source "$XOVIUM_PREFIX/scripts/ros-env.sh"
ros2 topic echo /mavros/state --once
ros2 topic echo /mavros/imu/data --qos-reliability best_effort --once
```

Sessions with ROS installed start MAVROS and a local MAVLink router by default.
The router uses the UDP ports from **Advanced** for QGroundControl and other
MAVLink applications. MAVROS gets its own loopback endpoint, normally UDP
14750. The installer picks the next free assignment if you already use that
port. The automatic router binds only to localhost and disables its TCP server.
MAVROS uses the autopilot-specific configuration and the selected vehicle's
system ID. The session manages both processes and saves `ros.log` and
`ros-router.log` beside the simulator logs.

If another service holds a router input or command port, the automatic
router chooses a free loopback port between 14800 and 14899 for that session.
Use the port printed at startup or read the session's `ros.conf` before
sending commands. QGC and app telemetry destinations, saved port settings,
and manually started routers stay unchanged.

ArduPilot SITL starts sensor, position and status streams on SERIAL0 even
when no ground station requests them. These defaults also apply to direct
MAVLink sessions. Saved stream parameters and live requests take precedence.
MAVROS targets the vehicle's system ID and sends commands as system 255,
component 191. If you have changed ArduPilot's `SYSID_MYGCS`, set
`XOVIUM_AP_GCS_SYSID` to that value before launch so RC overrides reach
the vehicle. To update an existing ROS installation after pulling the
changes, run `./install.sh --cli --refresh-launchers`.

- Use `--no-ros` to keep MAVLink and skip MAVROS for one session.
- Use `--no-router` to go directly to QGroundControl and skip MAVROS.
- Use `--router` to reuse a manually started router. Restart it after installation
  so it picks up the new MAVROS endpoint in `tools/mavlink-router/main.conf`.

From a Git checkout with ROS sourced, run
`python3 tests/ros_sitl_smoke.py "$XOVIUM_PREFIX" --simulator sih`
to check disarmed state, IMU, GPS, and simultaneous MAVLink heartbeats at the
QGC and primary app ports. Close other listeners on those ports first.
Use `--system-id N` for vehicles with a custom MAVLink system ID.

### Manage or remove an installation

```bash
./install.sh --cli --status
./install.sh --uninstall --dry-run
./install.sh --uninstall
```

Uninstall removes managed software and system packages added for it, including the shared library. Back up edited models and worlds first. It keeps the installer, its build prerequisites and pre-existing packages. Use `--keep-system-packages` to remove only the workspace files.

For more commands, run `./install.sh --cli --help`. If setup was interrupted, rerun the installer to resume.

### Unreal sensors

Unreal 5.6.1 includes Xovium Sensors and reads supported definitions from the
selected `.xovmodel` export. Press **F4**, choose a sensor type, and click **Add
selected sensor type**. Select an instance to edit its mount, rate, noise, bias
and type-specific settings, then press **Apply configuration**. The panel also
provides enable, disable, reset and remove controls. **F4**, **Escape** or **Close**
returns to simulation; camera keys **1–3** remain available with the panel closed.

| Sensor group | Available measurements |
| --- | --- |
| Motion and navigation | IMU, GNSS with optional Real GPS receiver model, barometer, altimeter, magnetometer, airspeed, DVL |
| Images and vision | RGB, depth, RGBD, segmentation, bounding boxes, thermal, wide-angle, logical camera, optical flow |
| Range and interaction | CPU LiDAR, GPU LiDAR, contact, force-torque, touch, optical tactile |
| Environment | Scalar/vector environmental probes and logical audio |

Mounts use forward/left/up (FLU) metres and roll/pitch/yaw radians. IMU readings
use sensor-local forward/right/down (FRD), m/s² and rad/s; a stationary level IMU
reports about **−9.80665 m/s² on Z**. Rates range from **0.01 Hz to the physics
rate**: 250 Hz by default, or 500/1000 Hz with the launcher's `--hz` option.
Non-divisor rates have up to one physics step of timing quantization. Noise is
seeded per sensor; seed edits take effect on **Reset**.

**Save model profile** and **Load model profile** store and explicitly restore
complete sensor configurations under the Unreal project's `Saved/SensorProfiles`.
They preserve the original `.xovmodel`. **Start typed recording** records all
sensor families under `Saved/SensorRecordings`; closing the panel keeps recording
active. Use **Stop recording and finish file** before exporting the file with
`XoviumSensors/Tools/xovrec.py` from the installed shared plugin directory.

Measurements are simulation-only unless explicitly selected as PX4 inputs in F4.
Managed IMU, GNSS/Real GPS, magnetometer, barometer, airspeed, one LiDAR range cell
and downward optical flow have routing support. Unselected channels retain the
existing flight inputs, and PX4 synchronization remains at 250 Hz. These routes
have disarmed validation; armed flight and closed-loop control remain unverified.
The [PX4 routing guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/Px4Routing.rst) describes conversions, fallback
and receiver limits. The [sensor audit](https://github.com/Xovium-Tech/xovium-installer/blob/main/reports/sensor-stabilization.rst) records measured coverage
and remaining correctness issues.

The default Unreal barometer applies repeatable 1 Pa RMS pressure noise and adjusts the corresponding pressure altitude. This models small measurement changes in level flight so identical rounded values do not trigger PX4's stale sensor check. PX4 still checks for stale data. Ground truth, explicitly routed barometer measurements and missing samples stay unchanged.

RGB and other rendered sensors require a GPU, including for offscreen capture.
Numeric sensors and the same manager APIs work headlessly. In Unreal Editor,
the Content Browser shows plugin content and initially selects **Xovium Sensors**.
Open it with **Ctrl+Space**, then duplicate a supplied Blueprint and its generic
definition, set the definition's **Sensor Class**, and instantiate it with
**Add From Definition**. The [runtime and Blueprint guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/RuntimeSensors.md)
contains node connections, lifecycle examples and the detailed sensor inventory.
Use the [SDF import guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/SdfImport.rst) and
[recording guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/Recording.rst) for those workflows.

To repair an existing Unreal installation after updating this installer:

```bash
./install.sh --refresh-unreal --jobs 4
```

This rebuilds the bridge and sensor modules, preserves the project's shared
`Plugins` link, and checks managed files before replacement. C++ changes require
a rebuild and editor restart; runtime creation uses already-compiled classes.

For the optional hardware ray-traced LiDAR on UE 5.6.1 Linux, use a GPU with Vulkan
ray queries. Close Unreal and run one of these commands. The first requires Git
access to the private repository owned by `syvixi`. The second uses a local checkout.

```bash
./install.sh --cli --refresh-unreal --unreal-rt-lidar
./install.sh --cli --refresh-unreal --unreal-rt-lidar ../xovium-rt-lidar-plugin
```

The same flag works with `--unreal-engine UE_ZIP` for a new installation.
Open F4 in simulation and add `rt_lidar`. New RT sensors scan downward from
−75° to −30° over 360° at 10 Hz with 720 × 16 beams and a 0.1–250 m range.
The airborne preset uses 3 mrad divergence, nine sub-rays, up to two returns,
a 0.0001 threshold and 1 m echo grouping. Saved settings remain in effect.
Standard installations keep CPU and depth-rendered LiDAR and require no
private plugin access. Later refreshes retain the installed backend. Repeat
the flag to update both the plugin and sensor defaults.

The installed `scripts/unreal-engine/editor.sh` uses consistent window/menu
scaling to avoid oversized Linux popup menus. Pass `--high-dpi` to use monitor
DPI scaling instead.

## Configuration

### Shared models and worlds

Installing a simulator creates a common asset library inside the installation:

```text
xovium/
  tools/xovium-model-editor/          # Installed desktop editor and native tools
  shared/
    models/
      cessna/model.xovmodel          # Editable portable Cessna project
      rover/model.xovmodel           # Editable portable rover project
      cessna/source/                 # Original PX4 SDF, meshes and textures
      rover/source/                  # Original PX4 R1 source
      rover/physics.json             # Isaac, FlightGear and lightweight rover dynamics
      custom/model.xovmodel          # Optional vehicle selected in the installer
    worlds/
      baylands/source/               # World plus local Baylands and water meshes
      dynamic_terrain/terrain.json    # Shared origin, imagery/elevation and cache settings
      dynamic_terrain/source/        # Streamed Gazebo world source
    transform/model-tool/            # Native C++ .xovmodel converter
    transform/cache/model-exports/   # Conversion signatures and output hashes
    transform/                       # Runtime adapters, world converters and Unreal importer
    cache/                           # Verified downloads and terrain cache
  simulation/<simulator>/
    models/                          # Generated simulator assets
    worlds/
    bridge/
    plugins/
```

Before each simulator starts, Xovium checks the `.xovmodel` bundles under `shared/models`. It uses the C++ model converter to prepare Gazebo SDF, Isaac/lightweight USD, FlightGear AC3D/XML, or Unreal native packages. Unchanged bundles reuse their existing outputs. A changed bundle, converter or adapter, or a missing output triggers conversion for the requested simulator. Concurrent starts share a conversion lock; a failed conversion stops startup and preserves the previous complete model. Locally edited generated files are protected from replacement.

Baylands is downloaded once from pinned Gazebo Fuel releases with SHA-256 verification; its exported worlds reference local assets. Dynamic terrain uses the providers and origin in `shared/worlds/dynamic_terrain/terrain.json` and downloads tiles as needed.

Isaac streams surrounding terrain while physics continues over loaded ground. It waits at startup, or when collision terrain near the vehicle is missing; distant tiles do not pause the simulation. Nearby tiles take priority, and scene changes are spread across frames.

Terrain plugins are downloaded from the pinned source releases of
[gz-dynamic-terrain-plugin](https://github.com/Xovium-Tech/gz-dynamic-terrain-plugin/releases),
[ue-dynamic-terrain-plugin](https://github.com/Xovium-Tech/ue-dynamic-terrain-plugin/releases), and
[isaac-dynamic-terrain-plugin](https://github.com/Xovium-Tech/isaac-dynamic-terrain-plugin/releases).
`backend/xovium/terrain-releases.json` records the exact release assets and SHA-256
hashes. The installer verifies each ZIP before extraction, reuses verified cached
archives offline, and builds against the selected local simulator and SDK. It does
not fetch an unpinned latest release or substitute local development snapshots.

Managed-file ownership checks protect local edits. Existing Unreal project class
names, shared terrain configuration and built-in disk caches remain compatible.
Custom dataset URLs receive distinct cache identities. Standalone Isaac terrain
never controls the application's global timeline; Xovium still waits for safe
collision coverage. Gazebo's launch configuration is an installer-owned resource,
so releases do not need to include development examples.

Use `./install.sh --refresh-launchers` to rebuild installed integrations from the
pinned releases. This also performs the existing launcher and bridge refresh work
and refuses locally modified managed source/configuration. Release upgrades update
the pins only after extracted-archive builds and simulator checks pass.

Open `shared/models/cessna/model.xovmodel` or `shared/models/rover/model.xovmodel` in [Xovium Model Editor](https://github.com/Xovium-Tech/xovium-model-editor), edit it, and save to the same path. Launch Xovium normally; conversion happens before simulator/PX4 processes start. Extra bundles can live in their own folders under `shared/models`; they appear in the launcher's model menu and are converted into the simulator's model library too. Use the model key shown by `--list-models` with `--model` for scripted launches. Custom bundles use the existing fixed-wing or rover physics adapter selected by their vehicle type.

The installed editor runs independently of the installer checkout:

```bash
"$XOVIUM_PREFIX/tools/xovium-model-editor/run.sh" \
  "$XOVIUM_PREFIX/shared/models/cessna/model.xovmodel"
```

For your own model, select an `.xovmodel` file and the Cessna or rover physics adapter in the installer. It becomes `shared/models/custom/model.xovmodel`; edit this installed copy afterward. Self-contained `model.sdf` imports remain supported and are packaged as portable bundles. Native simulators retain the selected adapter's physics and collision layout, while Isaac cameras retain their edited mounting transforms. Other sensor metadata requires the corresponding runtime support. Gazebo keeps the supplied SDF dynamics and native sensor definitions; joints, plugins and topic routing must match the selected PX4 airframe.

In Unreal and Isaac, the Cessna propeller, opposing ailerons, and elevator follow PX4 actuator commands. Visuals retain the Gazebo model's joint pivots, axes, limits, propeller direction, motor response, and rotor slowdown. The stock model has no Gazebo controllers for its rudder or flaps, so these remain at rest. This transfers the commanded visual motion; each simulator retains its own flight and contact physics, and Gazebo's servo PID dynamics are not reproduced.

Model changes are checked automatically on launch. After editing shared worlds, regenerate their installed exports:

```bash
./install.sh --refresh-assets
```

Shared source edits survive installer reruns. `scripts/models.sh shared --open` opens the model library. To prepare one simulator's portable models without starting it:

```bash
python3 -B "$XOVIUM_PREFIX/shared/transform/model_cache.py" --simulator flightgear
```

The R1 rover uses differential steering and reversible PX4 motor controls in every simulator. Gazebo supplies its native vehicle dynamics; Isaac uses PhysX vehicle dynamics; Unreal uses Chaos suspension and tire forces; FlightGear and the lightweight option use Xovium's native ground FDM. FlightGear renders the same streamed terrain geometry used by the rover's ground sampler. `rover/physics.json` configures the Isaac, FlightGear and lightweight adapters; Gazebo reads its SDF dynamics, and Unreal uses its compiled Chaos rover parameters.

To add shared assets to an older installation, rerun its selected installer sections so the new dependencies and bridges are built before using `--refresh-assets`.

## Testing

Run the Python installer and recording tests from a Git checkout:

```bash
python3 -B -m unittest discover -s tests -v
```

[CI](https://github.com/Xovium-Tech/xovium-installer/actions/workflows/ci.yml) validates source archive contents, builds the extracted installer and model editor, and checks Python and shell sources. Development tests, examples and detailed guides remain in Git and are excluded from source releases. Unreal automation commands and GPU requirements are in the [runtime guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/RuntimeSensors.md).

To test ArduPilot in a managed installation, use a Python environment with
`pymavlink`. Run the last two commands only for the Gazebo releases you installed.
Each test starts disarmed SITL, checks the vehicle type, firmware version, system
ID, attitude stream, GPS fix, position, elevation and heading, then stops the session.

```bash
XOVIUM_PREFIX=$(./install.sh --cli --print-prefix)
python3 -B tests/ardupilot_smoke.py "$XOVIUM_PREFIX"
python3 -B tests/ardupilot_smoke.py "$XOVIUM_PREFIX" --simulator ardupilot-gazebo-harmonic
python3 -B tests/ardupilot_smoke.py "$XOVIUM_PREFIX" --simulator ardupilot-gazebo-jetty
```

For all three native models, the smoke test compares the world heading, simulated
yaw and estimated heading at 25 seconds. It also checks the rover's initial
heading after GPS lock. The separate **armed Gazebo tests**
use the standard open SITL world and starter models. Align the Cessna spawn
with the runway if you edit the world. Run one command at a time with the
corresponding Gazebo release installed.

```bash
python3 -B tests/ardupilot_cessna_flight.py "$XOVIUM_PREFIX" --simulator ardupilot-gazebo-harmonic
python3 -B tests/ardupilot_cessna_flight.py "$XOVIUM_PREFIX" --simulator ardupilot-gazebo-jetty
python3 -B tests/ardupilot_iris_flight.py "$XOVIUM_PREFIX" --simulator ardupilot-gazebo-harmonic
python3 -B tests/ardupilot_iris_flight.py "$XOVIUM_PREFIX" --simulator ardupilot-gazebo-jetty
python3 -B tests/ardupilot_rover_drive.py "$XOVIUM_PREFIX" --simulator ardupilot-gazebo-harmonic
python3 -B tests/ardupilot_rover_drive.py "$XOVIUM_PREFIX" --simulator ardupilot-gazebo-jetty
```

Each armed test launches headless SITL on loopback with routing, ROS and
QGroundControl off by default. It uses separate mission and parameter storage under the
session log directory, compares MAVLink with Gazebo's pose, waits for normal
pre-arm checks and prints the path to `flight.jsonl`. The two aircraft tests
verify automatic disarming after landing.

- Cessna takes off from the ground, flies a right-hand circuit at 32 m and
  lands along the starting heading. The test checks heading on both straight
  legs, touchdown position, rebound, attitude and a complete stop on the runway.
- Iris climbs to 5 m, flies 8 m north and 4 m east, then returns and lands.
  The direct test supplies terrain 60 m below home to reproduce an edited
  runway with ground station terrain data. It also checks current in hover.
- R1 arms in Hold, drives forward in Manual and turns right and left in
  Steering. It stops in Hold, reverses in Manual, stops again and disarms.
  The test checks signed travel, steering rate, heading, left and right motor
  outputs and two seconds of standstill at each stop.

For **simultaneous ROS 2 and MAVLink control**, install the ROS option and
add `--ros` to any of the armed tests. Close QGroundControl and other clients
on the configured QGC and primary app ports first. For example, run all
three on Harmonic with the following commands. Substitute
`ardupilot-gazebo-jetty` for Jetty.

```bash
source "$XOVIUM_PREFIX/scripts/ros-env.sh"
python3 -B tests/ardupilot_iris_flight.py "$XOVIUM_PREFIX" --simulator ardupilot-gazebo-harmonic --ros
python3 -B tests/ardupilot_cessna_flight.py "$XOVIUM_PREFIX" --simulator ardupilot-gazebo-harmonic --ros
python3 -B tests/ardupilot_rover_drive.py "$XOVIUM_PREFIX" --simulator ardupilot-gazebo-harmonic --ros
```

The test starts the local router and MAVROS in a separate ROS domain. It checks
state, IMU, GPS, local position, compass heading and relative altitude before
requesting extra MAVLink messages. It monitors the QGC feed independently.
MAVLink commands select the initial mode and ROS arms each vehicle. Iris
follows MAVLink position targets and lands on a ROS mode command. Cessna
receives a MAVLink mission and enters Auto through ROS. R1 uses ROS RC
overrides and switches to Hold through the MAVLink command port. Each run
checks movement in Gazebo and confirms disarming on both interfaces.

Simulator integration requires the corresponding installed runtimes and is not part of CI. A successful installer build does not establish compatibility with every GPU, driver or simulator combination.

## Known limitations

- An extended Isaac session has been observed to terminate with **SIGSEGV (exit 139)** inside NVIDIA's `libomni.graph.core.plugin.so`. The trigger is undetermined; camera switching or missing terrain has not been established as the cause. This observed crash remains unresolved.
- Dynamic terrain is streamed around the vehicle, rather than an independently moved editor camera. Views beyond the loaded region can show its boundary.
- Geometry conversion does not translate simulator-specific aerodynamic plugins. Cessna retains each bridge's airplane dynamics; FlightGear uses the supplied Rascal YASim dynamics as an approximation.
- PX4's built-in airplane SIH does not gain terrain collision from a viewer world. Rover ground physics does use the chosen Baylands heightfield or streamed elevation.

## License

BSD 3-Clause. Copyright (c) 2026 Xovium Tech. See [LICENSE](LICENSE) and [third-party notices](THIRD_PARTY.md). Downloaded simulators, assets and dependencies retain their own licenses.
