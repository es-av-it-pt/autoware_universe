# dummy_object_injector

Bridges ETSI ITS CPM-TS (TS 103 324) Collective Perception Messages into
Autoware `DetectedObjects`, so V2X objects can be fed to the multi-object
tracker. See [data_flow.md](data_flow.md) for how it works, and
[field_traceability.md](field_traceability.md) for which CPM fields are
sent, read, or ignored.

## Prerequisites

This package is developed and tested against **Autoware 1.8.0**. After
cloning the `autoware` workspace repo, checkout before building:

```bash
git checkout 1.8.0
```

## Build

From the workspace root after pulling the source repositories, configure
`autoware_universe` with this branch and, with the dependencies sourced:

```bash
# whole workspace (if the previously compiled version isn't exactly v0.51.0)
colcon build

# or only the changed packages
colcon build --packages-select dummy_object_injector autoware_multi_object_tracker

source install/setup.bash
```

## Run

### 1. Get the sample map

The node needs a map loaded for `/map/map_projector_info` to be available.
For testing, `sample-map-planning`, from the [planning simulation tutorial](https://tier4.github.io/autoware-documentation/latest/tutorials/ad-hoc-simulation/planning-simulation/)
was used. Download and unzip it:

```bash
mkdir -p ~/autoware_map
gdown -O ~/autoware_map/sample-map-planning.zip \
  'https://drive.google.com/uc?id=1499_nsbUbIeturZaDj7jhUownh5fvXHd'
unzip -d ~/autoware_map ~/autoware_map/sample-map-planning.zip
```

Alternatively, download it from inside a browser at the [link](https://drive.google.com/file/d/1499_nsbUbIeturZaDj7jhUownh5fvXHd/view)
and unzip it manually.

### 2. Launch Autoware with the map

```bash
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=$HOME/autoware_map/sample-map-planning \
  vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit
```

### 3. Start the node

In a sourced terminal:

```bash
ros2 launch dummy_object_injector dummy_object_injector.launch.xml
```

### 4. Publish a test CPM

In another sourced terminal. Run the script the script:

```bash
python3 <workspace>/src/.../perception/dummy_object_injector/publish_cpm_ts_static.py
```

You can also remove the comments on the second objects (which showcases a
different measurement delta time, as well as velocity).

## Notes

- The node needs `/map/map_projector_info`, so a map must be loaded. Without it,
  every CPM is dropped with a "map_projector_info not yet received" warning.
- The test script's reference coordinates are for the Autoware
  `sample-map-planning` map. For a different map, update the script.
- Output is remapped to the tracker's `dummy` detection channel; the
  multi-object tracker must have the channel enabled to consume it.
