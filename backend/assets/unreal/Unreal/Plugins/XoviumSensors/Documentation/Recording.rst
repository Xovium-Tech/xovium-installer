Typed sensor recording
======================

Xovium's native Unreal 5.6.1 recorder observes the existing typed measurement
bus. It records every implemented measurement family, including IMU, NavSat /
Real GPS, atmosphere, magnetometer, DVL, force-torque, contacts, touch,
environmental probes, logical audio/camera, RGB/depth/RGBD, segmentation,
bounding boxes, thermal, wide-angle, optical tactile and CPU/GPU LiDAR.
Triggered frames follow the same path. This is a Xovium facility rather than a
Gazebo transport-log implementation. It does not change the existing PX4 flight
sensor or actuator exchange, camera integrations, or DynamicTerrain.

F4 controls
-----------

Open F4 and choose Start typed recording. By default this records all sensors
on the panel's vehicle. Closing F4 keeps recording active. Stop recording and
finish file drains queued data before reporting Complete. The 10 Hz status
shows the path, accepted/written/rejected/lost counts, queue size and file size.
A Failed state includes the reason; a failed recording must not be treated as
complete.

The options field accepts a strict partial JSON object. For example::

    {"sessionName":"test-flight","sensorIds":["imu_main","barometer"],
     "bRecordPhysics":true,"maxQueuedMiB":256,"maxRecordMiB":256,
     "maxFileMiB":4096}

Sensor IDs are case-sensitive model IDs, not display names. An empty sensorIds
array records all sensors. Omit vehicleIds for the panel's vehicle; set
``"vehicleIds":[]`` explicitly to include all vehicles. Native/Blueprint APIs
also accept runtime FGuid instance IDs to select several particular vehicles.
Defaults create a unique file under Saved/SensorRecordings. The optional
``directory`` changes the output directory. Files use
``sessionName-<unique UUID>.xovrec`` and never overwrite an existing file.
Invalid options leave the active recording unchanged. Start while already
recording returns false. Sensors can still be added, configured, disabled,
reset or removed while recording.

Blueprint and headless use
--------------------------

No widget is needed. Use these exact Blueprint connections:

1. Get World Subsystem, class SensorWorldSubsystem -> subsystem reference.
2. Make SensorRecordingOptions -> Options input of Start Recording, with the
   subsystem reference as Target. Empty VehicleIds/SensorIds record all.
3. Branch on the bool return. On false, read RecordingError from that subsystem.
4. On a UI timer or your control event, call Get Recording Status. Break
   SensorRecordingStatus to read State, Path, Error and the counters.
5. Connect your stop event -> Stop Recording with the same subsystem Target.
   Branch on the return and inspect Error. Stop is synchronous: queued data is
   drained and the footer flushed before it returns.

The same C++ API is available from UWorld::GetSubsystem<USensorWorldSubsystem>().
Call StartRecording / StopRecording on the game thread. A recording belongs to
one world and ends during normal world-subsystem teardown. A forced process
exit, power loss or storage failure can leave an incomplete file; use the
reader's recovery mode below. A world may have one active recording. Different
worlds use independent files. Start after a stopped/failed session creates a new
file and retains the old one.

Payload and ordering guarantees
-------------------------------

The producer copies each published native structure before notifying subscriber
callbacks. The background worker owns that snapshot, so callback removal or a
later render-target update cannot corrupt queued image data. Per-sensor and
per-vehicle IDs, integer microsecond timestamps, calibration, capture/delivery
poses/times, bytes, point clouds, labels, normals, covariances and validity flags
are preserved. UObject references such as the mutable Texture preview are
omitted; immutable CPU Pixels/Data are recorded. No new sensor samples are
invented by the recorder.

Records follow game-thread publication order, with a monotonic sequence number.
GPU capture timestamps can precede earlier-delivered records; use each payload's
capture and delivery timestamps. Sequence is delivery order, not a promise that
capture timestamps increase across asynchronous sensors or vehicles.

The file begins with engine/version, coordinate conventions and filter options.
It includes full configuration and class paths for sensors present at start
(``initial``), and ``created``, ``configured``, ``reset`` and ``removed`` events
at their manager boundaries. Configuration contains the definition asset path,
mounts, rates, seeds, noise and SDF metadata. Disabled sensors stop publishing;
re-enabling resumes the same lifecycle. Vehicle identity is independent of the
model's stable sensor ID. Optional ``physics`` records contain each fresh shared
physics state after environment overrides; duplicates/paused states are omitted.
These states are vehicle scoped and are included even with a sensor-ID filter.

This is a measurement archive, not a complete world replay or checkpoint. It
contains neither scene assets nor external dataset file contents, the random
engine's internal state, GPU state or PX4 packets. Keep the model, environment
and dataset assets separately when reproducing a run. Starting midway through a
run does not restart sensor noise. Runtime trigger/audio/touch commands are not
a separate command log; their measurement/status outputs are archived.

Limits and failures
-------------------

Encoding and disk writes happen on a single background worker. Snapshot copies
are made on the game thread. MaxQueuedMiB (1–1024) bounds estimated snapshot
storage, including the job being encoded. MaxRecordMiB (1–1024) separately bounds
the worker's single encoded buffer. Allocation granularity, small thread/queue
bookkeeping, filesystem buffers and the sensors' own buffers are additional.
These are recording budgets, not process-wide memory limits. MaxFileMiB
(1–1048576) bounds file bytes. Defaults are 256/256/4096 MiB respectively.

Queue exhaustion stops accepting new records and reports a rejected record;
already accepted records drain. Encoding or storage failure stops the writer,
counts accepted unwritten records as lost, and reports Failed. There is no
silent lossy fallback. Where storage permits, a failed footer records the error
and counters. Failed files or files lacking the final footer are incomplete.
Buffers flush approximately every 250 ms and on Stop; this is not a guarantee
of durable storage after power loss. Copying large streams and synchronous Stop
can cost game-thread time. Choose filters and budgets for the actual workload.

Independent reader and export
-----------------------------

The installed plugin includes Tools/xovrec.py, using only Python 3's standard
library. Examples from the plugin directory::

    python3 Tools/xovrec.py inspect /path/to/session.xovrec
    python3 Tools/xovrec.py export /path/to/session.xovrec --output /new/export
    python3 Tools/xovrec.py inspect /path/to/interrupted.xovrec --recover

Export writes records.jsonl, summary.json and lossless binary arrays in blobs/.
The destination must be a new directory. JSON array references have $binary and
bytes fields. Non-finite scalar floats use $float tags (nan, +inf, -inf); numeric
array blobs retain IEEE values and signed zero exactly. Importing this Python
module exposes records(), inspect(), export() and lazy unpack_array(). Inspect
and export return exit code 2 for incomplete or invalid recordings. Recovery
retains only the verified prefix, reports complete=false and the failure, and
never skips a corrupt record to invent continuity. --max-record-mib may be
raised to the writer's configured limit, up to 1024.

Version 1 file format
---------------------

Eight-byte ASCII magic ``XOVREC1\n`` is followed by framed CBOR maps. Each frame
has a little-endian uint32 payload length, little-endian uint32 standard CRC32
of the payload, then that many bytes. CBOR integers/floats are standard network
byte order and preserve native integer widths/ranges and IEEE sentinels. Maps
use text keys; ordinary containers have fixed lengths. Empty maps/arrays use
explicitly closed indefinite containers to avoid UE 5.6 FCborWriter's empty
finite-container context bug. Strings use UTF-8.

A typed record contains event, sequence, vehicle (UUID string), sensor_id,
time_us (int64), type (native UScriptStruct path), class (lifecycle events), and
data (property-name map). Raw uint8 arrays are CBOR byte strings. Other packed
homogeneous arrays contain ``{"$array":"<type>-le","count":N,"data":bytes}``.
Types include f32/f64, signed/unsigned integer widths, f64x3 (FVector XYZ), and
f64x4 (FQuat XYZW). Packed data is explicitly little endian. Non-numeric nested
arrays retain their per-element typed maps. This avoids expanding images/clouds
into individual CBOR numbers or rounding int64 timestamps through JSON doubles.

The session_end record includes complete, error, accepted, written, rejected and
lost. A complete file has contiguous sequence numbers, written=accepted, zero
rejected/lost, no error, and no data after its footer. The reader verifies all
framing, CRCs, array sizes, sequence and completion counts before declaring
completion. Property names and explicit array encodings make files readable
without loading Unreal or the Blueprint classes.

Validation
----------

Xovium.Sensors.Recording tests populated round trips for all 22 measurement
families (including optical flow) plus configuration/physics, immutable snapshots, exact int64/IEEE data,
lifecycle and callback removal, duplicate model IDs on different vehicles,
filters, normal teardown, queue/encoding/file limits and real F4 controls.
Tools are independently decoded by tests/unreal_recording_verify.py rather than
using the native encoder to assert its own output. Python tests cover corruption,
truncation, limits and export overwrite protection. RenderedStreams records real
RGBD and GPU LiDAR publications for two vehicles; CPU throughput records 24
lightweight sensors across four vehicles at 1000 Hz. These benchmarks are
workload measurements, not a guarantee of arbitrary camera counts or rates.
Latest measured results and local rollout evidence are tracked separately in the
implementation status and validation reports.
