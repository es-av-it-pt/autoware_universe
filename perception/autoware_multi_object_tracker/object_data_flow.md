# Multi Object Tracker Data Flow (0.50.2)

## What the launch file defines

File: `perception/autoware_multi_object_tracker/launch/multi_object_tracker.launch.xml`

- Lines 3-32 are launch arguments (`<arg ... default=.../>`).
  - These are defaults, not runtime subscriptions by themselves.
  - They include:
    - per-input topic names (`input/detectionXX/objects`)
    - per-input channel names (`input/detectionXX/channel`)
    - output remap targets (`output/objects`, `output/merged_objects`)
    - parameter YAML paths (`tracker_setting_path`, `data_association_matrix_path`, `input_channels_path`)
- Lines 35-64 pass those values into the node as parameters and remaps.
  - Remaps are explicit at lines 59-60.
  - YAML parameter files are loaded at lines 61-63.

## How active channels are selected

File: `perception/autoware_multi_object_tracker/src/multi_object_tracker_node.cpp`

1. The node reads all `input/detectionXX/channel` and `input/detectionXX/objects` parameters (lines 83-84).
2. It filters channels in the constructor parse loop:
  - if channel is empty or `none`, it is skipped (line 92) - thus not becoming active input streams.
3. For active channels, it loads per-channel behaviour flags from `input_channels.<channel>.flags.*` (lines 103-120) and optional names (lines 123-130).

## Where subscriptions are created

Subscriptions are now created in `InputManager::init`, not directly in the node.

File: `perception/autoware_multi_object_tracker/src/processor/input_manager.cpp`

- Input stream setup: lines 259-264.
- `DetectedObjects` subscription creation: lines 272-274.

The node only initialises the manager and installs the trigger callback:

File: `perception/autoware_multi_object_tracker/src/multi_object_tracker_node.cpp`

- `input_manager_->init(...)`: line 139
- `input_manager_->setTriggerFunction(...)`: line 140

## Message reception, transform, and queueing

File: `perception/autoware_multi_object_tracker/src/processor/input_manager.cpp`

For each incoming message in `InputStream::onMessage` (line 51):

1. Convert `DetectedObjects` to internal `DynamicObjectList` (line 57).
2. Apply uncertainty modelling if needed (lines 64-66).
3. Transform objects to world frame via odometry (lines 68-76).
  - Objects which are already world frames are not transformed (`perception/autoware_multi_object_tracker/lib/odometry.cpp`, line 148).
4. Convert/normalise shape representation and uncertainty (lines 78-105).
5. Apply channel trust policy for existence probability (lines 107-112).
6. Push into the per-stream deque (`objects_que_`) (lines 114-118).
7. Trigger the manager callback with stream index (lines 125-127).

The world-frame transform and odometry uncertainty happen in:

File: `perception/autoware_multi_object_tracker/lib/odometry.cpp`

- frame transform logic: lines 147-170
- optional odometry uncertainty injection: lines 172-181
  - world frame transformation relies on the ego pose, so if the pose is noisy, the object is treated as less precise.

## Trigger and batch construction across channels

File: `perception/autoware_multi_object_tracker/src/processor/input_manager.cpp`

- `InputManager::onTrigger` (line 285) only forwards trigger when the source stream matches `target_stream_idx_` (lines 288-289).
- `InputManager::getObjects` (line 365) builds a time window, pulls queued objects from all streams, sorts by timestamp, and returns a merged `objects_list` (lines 375-423).

File: `perception/autoware_multi_object_tracker/src/multi_object_tracker_node.cpp`

- `MultiObjectTracker::onTrigger` calls `input_manager_->getObjects(...)` (line 351).
- If ready, it processes each entry in time (message header timestamp) order (line 360). It's triggered by one selected stream, then consumes a synchronised time-bounded batch collected from all active streams.

## Per-object-list tracking cycle

File: `perception/autoware_multi_object_tracker/src/multi_object_tracker_node.cpp`

`runProcess` (line 401) does, in order:

1. Determine measurement time and ego pose for that timestamp (lines 407-421).
2. Predict existing trackers to measurement time (line 424).
3. Associate detections to trackers (line 426).
4. Update trackers with or without measurement (line 434).
5. Prune stale/overlapped trackers (line 437).
6. Spawn (new) trackers for unmatched detections (line 440).

## Association internals (score matrix + global assignment)

File: `perception/autoware_multi_object_tracker/src/processor/processor.cpp`

- Association entrypoint: `TrackerProcessor::associate` (line 69)
- Build score matrix from current trackers vs current measurements: lines 79-80
- Run assignment: line 81

File: `perception/autoware_multi_object_tracker/lib/association/association.cpp`

- `calcScoreMatrix(...)`: line 133
- `assign(...)`: line 72
  - Uses GNN (global nearest neighbour) solver (line 87)
  - Drops low-score matches below `score_threshold_` (lines 89-104; threshold initialised at line 42)

## Publish path

File: `perception/autoware_multi_object_tracker/src/multi_object_tracker_node.cpp`

- Immediate publish mode (no delay compensation): `onTrigger` -> `checkAndPublish(...)` (line 368).
- Delay compensation mode: timer callback `onTimer` decides when to publish (line 398).
- `checkAndPublish` prunes then calls `publish` (lines 449-452).
- `publish` outputs tracked objects via `processor_->getTrackedObjects(...)` (line 469) and publishes on `output/objects` (line 472).
- Optional merged detected objects are also published when enabled (lines 474-480).
