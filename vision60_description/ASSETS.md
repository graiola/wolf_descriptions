# Vision60 model provenance

The robot geometry, inertias, leg offsets, joint limits, semantic postures and
controller tuning originate from `graiola/vision60_description` commit
`c9f4855dbda3d5d718ae0462cc785a969e9b6b55`. That source package declares
`BSD-3-Clause` and names Gennaro Raiola as maintainer. That declaration identifies the source package; it does not assign new rights
or identify physical hardware dynamics.

`meshes/assets.json` records the size and SHA-256 of every retained robot asset.
The OBJ, material and texture bytes preserve their embedded
`https://github.com/mikedh/trimesh` exporter attribution. Installed robot assets
are the physical-model resource closure.

The LiDAR visual is shared through `sensors_description/meshes/velodyne`.
Its DAE is byte-identical to the former Vision60 `accessories/lidar.dae`, Go1
`lidar.dae` and Spot `velo.dae`. The DAE refers to `spot_mat.png`; the shared asset includes the original Spot
texture and preserves its bytes and the DAE's embedded authoring metadata. See the shared asset provenance for exact hashes and source terms.

Sensor mount positions, optical frames and all payload inertias remain robot
data. Shared sensor and control implementation files retain their existing
package licenses; the model's provenance does not relicense those helpers.
