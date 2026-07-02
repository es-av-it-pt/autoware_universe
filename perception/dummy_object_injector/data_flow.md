# dummy_object_injector — Data Flow

Bridges ETSI ITS CPM-TS (TS 103 324) into Autoware. Each incoming Collective
Perception Message (CPM) is converted into `autoware_perception_msgs/DetectedObjects`
and republished as if it were a local sensor detection, so the multi-object
tracker can fuse V2X objects with on-board perception.

## Diagram

```
   /map/map_projector_info ──┐
                             ▼
  ~/input/cpm ──▶ [ DummyObjectInjector ] ──▶ ~/output (DetectedObjects)
   (CPM-TS)          header check                  │
                     WGS84 → map projection        └─▶ multi_object_tracker
                     per-object conversion
```

## Topics

| Direction | Topic | Type |
|---|---|---|
| sub | `~/input/cpm` | `etsi_its_cpm_ts_msgs/CollectivePerceptionMessage` |
| sub | `/map/map_projector_info` | `autoware_map_msgs/MapProjectorInfo` (transient_local) |
| pub | `~/output` | `autoware_perception_msgs/DetectedObjects` |

The launch file remaps `~/output` to the tracker's dummy detection channel.

## Pipeline (`onCpmMessage`)

1. **Header check** — validate `ItsPduHeader`: `messageId == cpm` and
   `protocolVersion == 2`; capture `stationId`. Drop otherwise.
2. **Projection prerequisites** — require `map_projector_info`; drop if missing
   or if the map uses `LOCAL` projection (no geographic reference).
3. **Reference position** — range-check lat/lon, then project the CPM WGS84
   reference into the map frame with `geography_utils::project_forward` +
   `convert_height` (same path as `autoware_geo_pose_projector`).
4. **Timestamp** — convert `referenceTime` (ITS ms) to the output `header.stamp`.
5. **Objects** — iterate the `PerceivedObjectContainer` array, convert each
   object, dead-reckon it to `referenceTime`, and publish one `DetectedObjects`.

## Per-object conversion (`convertPerceivedObject`)

- **Position** — `ref + offset` (cm → m); optional z.
- **Classification** — CPM vehicle/VRU subclass → Autoware label; confidence → probability.
- **Velocity** — Cartesian → `twist` (m/s); yaw derived from the velocity
  vector. Polar velocity is not yet supported (warned and dropped).
- **Dimensions** — `objectDimension` (dm → m).

CDD out-of-range / unavailable sentinels are rejected per field (object skipped
for a bad position; the affected field omitted otherwise).

## Time handling

- `referenceTime` is `TimestampIts` (ms since 2004-01-01 UTC, leap-second
  adjusted); converted to ROS Unix time (inverse of `utils.py::get_t_its`).
- `measurementDeltaTime` gives each object's measurement time
  (`referenceTime + delta`). All objects share one `header.stamp`
  (`referenceTime`); each moving object is dead-reckoned by `-velocity·delta` to
  that instant.

## Notes / limitations

- `numberOfPerceivedObjects` is the sender's total count and may exceed the
  transmitted array; the array is authoritative and is iterated directly.
- Grid (meridian) convergence between true-ENU offsets and the map grid is
  not corrected — small at V2X ranges.
- `objectId` is not propagated to the output (the tracker assigns its own ids),
  so objects are converted even if it is absent; it is used only for logging.

## Test script

`publish_cpm_ts_static.py` publishes a static CPM at 10 Hz with real WGS84
coordinates; objects with a velocity are integrated over time. `utils.py`
provides the ROS↔ITS timestamp conversion.
