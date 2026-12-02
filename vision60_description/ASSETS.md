# Vision60 model provenance

The robot geometry, inertias, leg offsets, joint limits, semantic postures and
controller tuning were consolidated from `graiola/vision60_description` commit
`c9f4855dbda3d5d718ae0462cc785a969e9b6b55`. That source package declares
`BSD-3-Clause` and names Gennaro Raiola as maintainer. This move preserves that
declaration; it does not assign new rights or identify hardware dynamics.

`meshes/assets.json` records the size and SHA-256 of every retained robot asset.
The OBJ, material and texture bytes are unchanged, including their embedded
`https://github.com/mikedh/trimesh` exporter attribution. Only assets reachable
from the physical model are installed. Unreferenced previews, an aggregate GLB,
unused accessory meshes and unused material variants are not runtime inputs.

The LiDAR visual is shared through `sensors_description/meshes/velodyne`.
Its DAE is byte-identical to the former Vision60 `accessories/lidar.dae`, Go1
`lidar.dae` and Spot `velo.dae`. The original DAE refers to `spot_mat.png`;
the Vision60 and Go1 copies lacked that texture. The shared asset includes the
original Spot texture, preserving its bytes and the DAE's embedded authoring
metadata. See the shared asset provenance for exact hashes and source terms.

Sensor mount positions, optical frames and all payload inertias remain robot
data. Shared sensor and control implementation files retain their existing
package licenses; consolidating the robot does not relicense those helpers.
