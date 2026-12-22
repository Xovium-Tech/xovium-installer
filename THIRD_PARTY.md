# Third-party code

The root [LICENSE](LICENSE) covers Xovium's original code. Bundled third-party
files retain their own notices:

- The Xovium Sim installer fetches [xovium-sim](https://github.com/Xovium-Tech/xovium-sim)
  and [dynamic-terrain-headless](https://github.com/Xovium-Tech/dynamic-terrain-headless)
  at the revisions in [sources.json](backend/assets/xovium-sim/sources.json).
  The installer includes Xovium Sim's BSD 3-Clause `core/LICENSE` alongside
  `core/models/LICENSE`, `core/px4/LICENSE`, `core/THIRD_PARTY.md` and the
  terrain library's `LICENSE`.
  PX4 SITL, Unreal Engine and map tiles are supplied separately.

- `backend/assets/flightgear/vehicle_state.cpp`: copyright 2020 ThunderFly s.r.o.,
  BSD 3-Clause. The full notice is retained in the file.
- `backend/assets/flightgear/native-camera` contains the aircraft camera and
  GStreamer capture sources (GPL-2.0-or-later) and patch script from the GT 22
  install kit's `FlightGearSimulator/native-camera`. The camera settings come
  from the kit's Rascal aircraft. The installer fetches FlightGear and SimGear
  2020.3.18 sources using SHA-256 digests in `backend/installers/flightgear_cameras.py`
  and builds the modified executable locally. The directory includes
  `COPYING.flightgear` and `COPYING.simgear`.
- `backend/assets/unreal/native/vendor/terrain`: Xovium Tech dynamic terrain
  core, BSD 3-Clause; its full license is retained in that directory.
- `backend/assets/model-library`: portable RC Cessna and R1 rover editing
  templates from PX4 1.16.0's Gazebo models, BSD 3-Clause. Their upstream license
  is retained beside the bundles and inside each bundle's source assets.
- `backend/assets/unreal/Unreal/Plugins/XoviumSensors/ThirdParty/RealGps`:
  Xovium-Tech Real GPS receiver core, copyright 2026 Xovium Tech, BSD 3-Clause.
  The full license, pinned revision, source hashes and the documented runtime
  configuration extension ship with the source and installed plugin.
- `backend/assets/unreal/Unreal/Plugins/XoviumSensors`: Gazebo compatibility
  adaptations retain Apache-2.0 notices, the full license and contributor
  attribution in `ThirdParty`. Exact reference versions and source hashes are
  recorded in [the source lock](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/gazebo-source-lock.json); this does not bundle or
  link Gazebo's runtime into Unreal.
- DVL's least-squares solver uses Unreal's Eigen 3.4.0 headers with
  `EIGEN_MPL2_ONLY`. The MPL-2.0 text and source-availability notice ship in the
  sensor plugin's `ThirdParty` directory; Eigen template code is compiled into
  the sensor Core module.

`tools/xovium-model-editor` links the Xovium Model Editor repository as a pinned
submodule. Its own license and third-party notices travel with the installed
editor under `xovium/tools/xovium-model-editor`.

The shared library seeds RC Cessna and R1 rover assets from the selected PX4
Gazebo model checkout, retaining their included notices. The Baylands scene
downloads OpenRobotics' **baylands** and **Coast Water**, version 3, from Gazebo
Fuel under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Attribution,
source URLs and archive hashes are installed in
`shared/worlds/baylands/sources.json`. Xovium converts their meshes, materials,
coordinates and collision data into native simulator formats. Dynamic terrain
imagery and elevation remain subject to their providers' terms; provider URLs
are editable in the shared terrain configuration.

Optional Unreal **Buildings and LiDAR** uses the BSD-3-Clause exporter from
[Xovium Dynamic Terrain](https://github.com/Xovium-Tech/ue-dynamic-terrain-plugin)
in `backend/assets/open_scene`. No scene data is bundled. During installation,
[Overture Buildings](https://docs.overturemaps.org/attribution/) supplies
footprints under ODbL 1.0, © OpenStreetMap contributors, Overture Maps Foundation.
The exported GeoJSON contains the contributors for each feature. Retain the
[regional Mapzen Terrain Tiles credits](https://github.com/tilezen/joerd/blob/master/docs/attribution.md).
Swiss airborne LiDAR and SWISSIMAGE are ©swisstopo and subject to the
[Swiss open data terms](https://www.swisstopo.admin.ch/en/terms-of-use-free-geodata-and-geoservices).
The scene manifest records source URLs, dates and height estimates.

The optional live worker reads [Overture Transportation](https://docs.overturemaps.org/attribution/)
for roads and bridge segments, © OpenStreetMap contributors and Overture Maps Foundation (ODbL 1.0).
Estimated vegetation uses [WRI and Meta High Resolution Canopy Height Maps](https://registry.opendata.aws/dataforgood-fb-forests/),
[ESA WorldCover 2021](https://esa-worldcover.org/en/data-access) and
[ESA WorldCover annual composites](https://registry.opendata.aws/esa-worldcover-vito-composites/)
under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Contains modified
Copernicus Sentinel data (2021). The worker resamples heights and land cover,
estimates missing tree and shrub heights and derives colours from the imagery.

FlightGear's Cessna adapter copies the Rascal YASim dynamics by Curtis Olson
from the PX4 FlightGear bridge. Its source comments and GPLv3 license are kept
beside the copied dynamics in the shared template and generated aircraft folder.

The GUI bootstrap downloads raylib, Dear ImGui and rlImGui at the revisions in
`app/dependencies.json`. Their licenses are kept with the downloaded sources in
`.build/deps/`. These dependencies are not bundled in the source release.

PX4, QGroundControl, Gazebo, FlightGear, MAVLink Router, NVIDIA Isaac Sim and
Unreal Engine are installed separately under their respective licenses. The
installer's license does not replace those terms.

The optional Gazebo catapult uses [gz-catapult-plugin v0.1.0](https://github.com/Xovium-Tech/gz-catapult-plugin/tree/v0.1.0)
(BSD 3-Clause, Xovium Tech). The installer builds it from source and retains
its license in each simulator's `plugins/catapult/source` directory.

Gazebo's optional [Real GPS v0.2.1](https://github.com/Xovium-Tech/gz-real-gps-plugin/tree/v0.2.1)
receiver and PX4 bridge adapter use the BSD 3-Clause license, copyright 2026
Xovium Tech. The installer pins commit `fa66dd1ed880847841b15101c53f9a4ee2cb4f8f`
and keeps its source and license in `cache/gz-real-gps-plugin-v0.2.1`.
The Enhanced camera v0.3.0, Realistic camera v0.4.0 and battery v0.2.0
plugins also retain their Xovium Tech BSD 3-Clause licenses in the corresponding
Gazebo plugin source directories. The Realistic camera and battery require
separate access to their private repositories.

The optical-flow image tracker adapts PX4 OpticalFlow (2017 PX4 Development
Team) and AIT KLT tracking (2016 AIT, ETH Zurich), both BSD-3-Clause. Complete
notices, license conditions and native changes ship in the sensor plugin's
`ThirdParty` directory and adapted source. It links the installed Unreal
OpenCV 4.5.5 runtime; the engine-supplied Apache-2.0 license is retained there.
The independent Gazebo Classic/PX4 estimator test uses pinned unmodified sources
and system OpenCV 4.6.0. See [the optical-flow guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/OpticalFlow.rst) for the exact commits.

The optional [Xovium cloud plugin](https://github.com/Xovium-Tech/xovium-clouds-plugin)
is distributed separately through a private repository. The installer fetches
the pinned source when clouds are enabled and a local build needs it.

The optional ArduPilot installation builds [ArduPilot 4.6.3](https://github.com/ArduPilot/ardupilot/tree/3fc7011a7d3dc047cbb17d8bd98ee94577d144c6)
(GPLv3) and, for Gazebo, [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo/tree/08b6199d7bfd16a984ed91b5bfb494533ad2720b)
(LGPLv3) from source. Their checkouts retain their licenses and model notices
under `ardupilot/source` and `ardupilot/gazebo`. The ROS 2 option installs
ROS 2 Jazzy and MAVROS from Ubuntu packages provided by the ROS project.
It downloads the [GeographicLib EGM96 grid](https://geographiclib.sourceforge.io/C++/doc/geoid.html)
for MAVROS under `tools/ros/geoids`.
