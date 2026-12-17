# traver-common (`common`)

Common data types, geometry primitives, coordinate transform buffer, costmap snapshot/collision helpers, timestamp utilities, and performance timer used across `traver-rs` and related Rust crates.

## Modules

- `geometry`: `Point2`, `Point3`, `Pose2`, `Pose3`, `Pose`, `Vector3`, `Path`, `interpolate_pose`, `interpolate_path`
- `time`: `Timestamp`, `current_timestamp`, `now_nanoseconds_system`
- `sensor`: `FrameId`, `Point3D`, `PointCloud`, `PointCloudBuffer`
- `tf`: `TfBuffer`
- `map`: `CostMap`, `CostMapStore`, `CollisionCtx`
- `perf`: `PerfTimer`

## Usage in Downstream Crates

In a downstream `Cargo.toml`:

```toml
[dependencies]
common = { git = "ssh://git@github.com/jfyang-cn/traver-common.git", branch = "main" }
```

For local co-development without pushing every edit, add a local `.cargo/config.toml` (ignored by git):

```toml
[patch."ssh://git@github.com/jfyang-cn/traver-common.git"]
common = { path = "../traver-common" }
```
