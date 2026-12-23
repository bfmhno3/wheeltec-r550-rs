# Vendor documents

Third-party reference material, kept to check the project's own documentation against.

These files remain the property of their copyright holders. The MIT license of this repository does not apply to them.

|File|Description|Copyright|
|---|---|---|
|[`c30d-v1_0.pdf`](c30d-v1_0.pdf)|C30D controller board schematic, REV 1.0, 3 sheets|© WHEELTEC|
|`r550-omni.stp`|CAD assembly of the omni robot, not in git; needed only to regenerate `urdf/`|© WHEELTEC|

The meshes in `urdf/meshes/` are derived from `r550-omni.stp`, so the same copyright applies to them.

The CAD assembly carries a Jetson Nano and an Orbbec depth camera; the real robot has a Raspberry Pi 5 and a USB RGB camera. The CAD shapes stand in for them as `computer_link` and `camera_link`.
