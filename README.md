# MID-3K — Raw LiDAR PointCloud2 messages

[Main dataset repository](https://github.com/kennedyk1/MID-3K) · [Dataset website](https://kennedyk1.github.io/MID-3K/) · [Metadata](https://github.com/kennedyk1/MID-3K/blob/main/metainfo.csv)

This repository contains the original uncompressed LiDAR messages used to produce the MID-3K depth and intensity modalities.

## Interactive viewer

[Open the bilateral-filter viewer](https://kennedyk1.github.io/MID-3K-pcdbin/bilateral-filter.html) to compare the RGB frame with sparse and filtered Range, Intensity, Reflectivity, and Ambient projections.

## Repository contents

| Path | Format | Count | Size | Description |
| --- | --- | ---: | ---: | --- |
| `pcdbin/` | ROS 1 serialized `sensor_msgs/PointCloud2` (`.bin`) | 3,083 | 19,397,203,195 bytes | Original Ouster point-cloud messages |

Every file stem matches its associated RGB, Thermal, Depth, and Intensity-label frame in the MID-3K dataset.

## Binary message format

Despite the directory name, the `.bin` files are not PCD files and are not raw `float32` XYZ arrays. Each file is a complete, little-endian ROS 1 serialized `sensor_msgs/PointCloud2` message. Decode its ROS metadata before reading the point payload.

All files have an organized 64 × 2,048 layout (131,072 stored points), a 48-byte point stride, and frame ID `os_sensor`. The nine scalar fields are `x`, `y`, `z`, `intensity`, `t`, `reflectivity`, `ring`, `ambient`, and `range`.

- `x`, `y`, `z`: Cartesian coordinates in metres.
- `intensity`: Ouster signal/intensity value.
- `t`: relative measurement time within the scan, in nanoseconds.
- `reflectivity`, `ring`, `ambient`: Ouster per-point attributes.
- `range`: radial range in millimetres; zero represents no return.

The message preserves the ROS header timestamp and PointCloud2 field metadata, which are absent from the derived PLY representation.

## LiDAR specification

| Field | Value |
| --- | --- |
| LiDAR | Ouster OS1-64-U |
| Organized resolution | 64 × 2,048 points per scan |
| Point count | 131,072 points per message |
| Byte order | Little-endian |
| Frame ID | `os_sensor` |

## Calibration and metadata

Use the canonical matrices in the main MID-3K repository for camera–LiDAR projection:

- [COLOR camera from LiDAR](https://github.com/kennedyk1/MID-3K/blob/main/calibration/color_lidar/calibration.yaml)
- [THERMAL camera from LiDAR](https://github.com/kennedyk1/MID-3K/blob/main/calibration/thermal_lidar/calibration.yaml)

Use [`metainfo.csv`](https://github.com/kennedyk1/MID-3K/blob/main/metainfo.csv) for scene metadata and reproducible cross-modality associations.

## Related repositories

| Data | Repository |
| --- | --- |
| RGB images | [MID-3K-rgb](https://github.com/kennedyk1/MID-3K-rgb) |
| Thermal images | [MID-3K-thermal](https://github.com/kennedyk1/MID-3K-thermal) |
| Depth images | [MID-3K-depth](https://github.com/kennedyk1/MID-3K-depth) |
| Intensity images | [MID-3K-intensity](https://github.com/kennedyk1/MID-3K-intensity) |
