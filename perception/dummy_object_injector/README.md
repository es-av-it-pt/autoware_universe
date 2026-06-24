# dummy_object_injector

Bridges ETSI ITS CPM-TS (TS 103 324) Collective Perception Messages into
Autoware `DetectedObjects`, so V2X objects can be fed to the multi-object
tracker. See [data_flow.md](data_flow.md) for how it works.

## Build

From the Autoware workspace root, with ROS 2 + Autoware dependencies sourced:

```bash
# whole workspace (if the previously compiled version isn't exactly v0.51.0)
colcon build

# or only the changed packages
colcon build --packages-select dummy_object_injector autoware_multi_object_tracker

source install/setup.bash
```

## Run

First, run Autoware with a map so it publishes `/map/map_projector_info`:

```bash
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=/path/to/sample-map-planning \
  vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit
```

Then start the node (in a sourced terminal):

```bash
ros2 launch dummy_object_injector dummy_object_injector.launch.xml
```

Publish a test CPM (in another sourced terminal). Run it from the package
directory — the script imports the local `utils.py`:

```bash
python3 <workspace>/src/.../perception/dummy_object_injector/publish_cpm_ts_static.py
```

## Notes

- The node needs `/map/map_projector_info`, so a map must be loaded. Without it,
  every CPM is dropped with a "map_projector_info not yet received" warning.
- The test script's reference coordinates are for the Autoware
  `sample-map-planning` map. For a different map, update the script.
- Output is remapped to the tracker's `dummy` detection channel; the
  multi-object tracker must have the channel enabled to consume it.
```
