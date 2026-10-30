DVL environmental tables
========================

``UDvlSensorComponent`` can read the same immutable scalar datasets as the
managed environmental sensor. It reuses the world registry, sparse space/time
interpolator, JSON/CSV/asset loader, coordinate conversions, manager and scheduler.
The target is Unreal Engine 5.6.1 and gz-sensors 10.1.1 from the pinned Gazebo Jetty
source lock. DVL remains simulation-only; the existing PX4 flight-sensor exchange
continues independently.

Selecting a source
------------------

``Dvl.WaterSource`` defaults to ``VectorField``. Existing profiles and
``SetVectorField`` calls retain their previous behavior, including the existing
F4 uniform-current control and ``WaterVelocityField`` name.

Select ``EnvironmentalDataset`` to use ``Dvl.WaterDataset``. Its source is either:

* ``DatasetId`` in ``SensorWorldSubsystem.SetEnvironmentalDataset`` or
  ``LoadEnvironmentalDatasetFile``;
* ``DatasetFile`` containing native dataset JSON or Gazebo-format CSV; or
* ``DatasetAsset`` referencing an ``EnvironmentalDatasetAsset``.

A file and an asset are mutually exclusive. File/asset preparation validates the
complete content and all requested variables before any configuration is queued.
Identical content/options share one compiled dataset. Runtime sampling performs
no file reads and does not copy complete field arrays. Relative file paths resolve
under the Unreal project; paths imported from project.json resolve relative to
that model export. ``EnvironmentalSensors.rst`` defines the shared JSON and CSV
formats, parsing rules and resource limits.

``VariableX``, ``VariableY`` and ``VariableZ`` select case-sensitive scalar names
(default ``u``, ``v``, ``w``). An empty axis contributes zero; at least one axis
must be selected. Values are world GLOBAL/ENU velocities in m/s, independently of
the grid's position-coordinate reference. Declared units must be ``m/s`` or empty;
CSV has no unit metadata, so its velocity columns must already contain m/s.
The native implementation converts the sampled vector into NED before applying
sensor mounting and reference-frame rotations. Published estimates remain
reference-local FRD in m/s.

For example, enter this partial DVL configuration in F4::

  {
    "bottomMode": "Never",
    "waterMode": "Always",
    "waterSource": "EnvironmentalDataset",
    "waterDataset": {
      "datasetId": "ocean",
      "datasetFile": "Plugins/XoviumSensors/TestData/dvl-current-example.csv",
      "fileFormat": "Csv",
      "variableX": "u",
      "variableY": "v",
      "variableZ": "w",
      "csv": {
        "timeColumn": "t",
        "xColumn": "x",
        "yColumn": "y",
        "zColumn": "z",
        "coordinates": "WorldEnu",
        "bStaticTime": false
      },
      "bRespectDatasetMetadata": false
    }
  }

The shipped example covers a ±10 km cube and 0–3600 seconds, with GLOBAL/ENU
current ``(1 + .001*t, 2 + .002*t, .1 + .0001*t)`` m/s. It is an authored test
field, not real ocean data. Use enough time slices to cover the simulation. Table queries occur at each
beam-bin midpoint, using the completed simulation boundary and the mounted
sensor pose. Each configured axis has its own temporal cursor and spatial grid.
Sparse/nonuniform grids and independent axis timelines are supported. A missing
spatial sample or exhausted temporal cursor contributes zero on that axis, as in
Gazebo, and increments ``WaterFallbackAxisSamples``. This is distinct from an
unbound dataset, which produces an unavailable water estimate.

Metadata and safe source compatibility
--------------------------------------

``bRespectDatasetMetadata=false`` reproduces the source's observable
behavior: DVL always advances time even when the dataset says static time, and
spherical queries use radians even when the dataset declares degrees. F4 and
``FDvlEnvironmentalStatus`` expose when those metadata are ignored. A one-slice
field therefore exhausts on its first time advance in this mode. A cursor reads
the final slice once, then exhausts on the next fresh sampling boundary.

``bRespectDatasetMetadata=true`` is an explicit native extension. It retains the
initial cursor for a static dataset and respects geodetic degree/radian metadata.
This makes a static one-slice current table usable. It does not change the ENU
basis or m/s units of the velocity values.

The actual source passes the Y field's session into the Z field's lookup. That
session contains an iterator belonging to a different grid. The captured source
can produce incorrect values for independent timelines, throw
``bad_optional_access`` for Z-only/XZ-only or exhausted-Y/live-Z inputs, and crash
at a terminal time slice. Native code always uses the owning axis's revision-bound
cursor. These failures are documented deviations, not behavior to reproduce.

Native sampling also follows the existing fresh-state contract: repeated queries
at one boundary reuse its cursors, and time cannot rewind without reset. Gazebo's
standalone sensor API can exhaust a final cursor when called twice at the same
time or invalidate it after a rewind. Normal native scheduling never publishes a
second sample for a stale state. The source fixture records these differences
explicitly rather than treating missing or erroneous source output as a pass.

Transactions and diagnostics
----------------------------

World dataset replacement and removal commit at the existing shared simulation
boundary. A valid replacement binds fresh per-axis cursors. If a new world
revision lacks a selected variable or has incompatible declared units, the DVL
retains its previous immutable dataset and reports that fact and its old revision.
The old data remain owned even after the registry releases them. Changing the
requested binding to an invalid variable is rejected before configuration commits.
Explicit removal clears the binding; restoring data allows the same sensor to
resume. Dataset changes do not reset noise state.

Rate, seed-setting, noise and mounting edits preserve the current table cursors
when the binding/content are unchanged. The configured seed takes effect on
explicit sensor reset, following the existing framework. Reset recreates temporal
cursors. Disabling stops sampling; re-enabling advances to the next actual
sampling boundary. No component Tick or per-bin Blueprint work is added.

Each water tracking estimate carries its source, dataset ID/revision, temporal
support flags, lookup timestamp, retention/metadata flags and fallback count.
``Get Water Dataset Status`` exposes binding state without requiring a new
measurement. F4 shows this data along with beam locks, velocity, covariance,
range, units and the existing simulation-only status. Invalid nested edits,
unknown fields, duplicate keys and type coercions are rejected atomically.

Blueprint connections
---------------------

The existing ``BP_DVLSensor`` and ``DA_GenericDVL`` inherit this implementation.
No new Blueprint class is required.

* Create: ``Get Sensor Manager -> Add From Definition(DA_GenericDVL)``. Retain
  the returned string ID. Read the component's configuration, set the DVL source
  and ``WaterDataset`` members, then call ``Configure Sensor`` on the manager.
* Shared data: ``Get World Subsystem(SensorWorldSubsystem) ->
  Set Environmental Dataset(DatasetId, Dataset)`` or ``Load Environmental Dataset
  File(DatasetId, File, Csv, CsvOptions)``. The change takes effect at a fresh
  simulation boundary, not inside the calling event.
* Sampling override: ``Event On Sample Sensor(State) -> Query Dvl Targets(State)
  -> Calculate Dvl(State, Targets) -> Publish Dvl Measurement``. Connect the
  event state to both query and calculation. The native calculation already
  applies configured noise. Calling the parent sampling implementation instead
  performs the same complete pipeline; choose one publication path.
* Custom water query: ``Sample Water Velocity(State, PositionNedM)`` returns NED
  m/s, the number of fallback axes and an error. Use the current supplied physics
  state. A false return leaves the output vector unchanged. A true return can
  include documented zero-current fallback values.
* Consumption: bind ``On Dvl Measurement`` on the world subsystem and filter both
  ``VehicleId`` and ``SensorId``. ``Break Dvl Tracking Measurement`` exposes the
  water dataset status and fallback count.
* Lifecycle: the existing enable, reset, configure and remove APIs apply. Removal
  during publication cancels future deliveries before destroying resources.

Profiles preserve all source references, variables, CSV options, metadata mode,
beam/tracking configuration, mounts, noise, seed and class/definition references.
World data themselves remain session state. Native project.json sensor parameters
accept a complete or partial ``dvl`` object plus ``noise`` / ``noise_stddev``;
unsupported DVL parameter names produce import diagnostics. The model-editor
schema and .xovmodel files are unchanged. Full SDF XML import and typed recording
remain separate unfinished requirements of the full sensor port.

Reference evidence
------------------

``tests/gazebo/dvl_environment_reference.cpp`` runs the actual pinned DVL and
Ogre2 in independent processes and captures 27 scenarios, 95 ordered boundaries
and 95 transport messages. The fixture records exact tables, coordinate metadata,
ordered calls, replacements, target kinematics and message timestamps. Producer,
source, executable and actual loaded-library hashes are included. Nine scenarios
were reproduced in independent processes with identical semantic output.

The reference includes three caught optional-access failures, one isolated
SIGSEGV, and one rejected all-empty configuration. Configuration rejection is
checked through actual rendering initialization/update, since a non-null factory
object can still contain an invalid tracking configuration. Failed source cases
are tested as native safety requirements, not compared to fabricated outputs.

The native comparison checks 85 safe water messages to a 1e-8 m/s velocity and
beam-covariance tolerance. Six ordered calls are explicitly classified as cursor
contract or unsafe-source deviations. The simultaneous source bottom/water case
contributes its water result; the previously documented source moving-target
entity lookup defect is not reproduced. Native coupled Chaos motion validates
physical target-point velocities, sensor mounting velocity and a time-varying
water table independently. The shared-dataset benchmark measures four vehicles
and 32 DVLs; its headless timing is not a rendered-flight performance claim.
