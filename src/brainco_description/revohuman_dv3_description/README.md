# RevoHuman DV3 glove description

This package supplies the bimanual DV3 glove model used by the vector retargeter's
`live --input revohuman` mode. Forward kinematics converts 21 encoder angles per
hand into skeleton landmarks in metres. Fingertips are the distal ends of the
DIP link meshes, not measured finger pads.

The model comes from the DV3 sanitized `urdf_dv3/ptv` export (SW2URDF 1.6.0,
2026-11-16). The left palm is the root; the right hand mirrors across the XZ
plane. Each hand has 21 continuous joints. The included standalone URDF uses
relative mesh paths. Its full SHA256 is:

```text
d071cd3ce6a050055456ff146c9844dcb46bbbde5e110aa960a47039fd1c7b01
```

## DV3 and DV1 are not interchangeable

SDK 0.1.1's `description/` contains DV1. The joint names match DV3, but all 21
joint origins or axes differ. The thumb flexion axis differs by about 30°;
CMR/MCP origins differ by 15–21 mm. Identical angles put fingertips 15–36 mm
apart. Using DV1 for a DV3 glove can silently produce incorrect pinch geometry.

The `ptv` variant includes finger sleeves. Its distal mesh endpoints differ by
no more than 1 mm from `ptv_camera_tactile`, with about half the mesh size
(25 MB). The `p` variant lacks sleeves and has tips 10–15 mm shorter; do not
substitute it. Joint origins and axes across DV3 variants agree within 1 mm.

## Layout and installation

```text
revohuman_dv3_description/
├── package.xml
├── CMakeLists.txt
├── urdf/dv3_ptv_sanitized_standalone.urdf
└── meshes/*.stl
```

This `ament_cmake` package installs `urdf/` and `meshes/` under
`share/revohuman_dv3_description`. Build it with colcon and source the resulting
workspace to make it available through the ament package index.

## Override the model directory

Pass `--revohuman-description <directory>` or set
`REVOHUMAN_GLOVE_DESCRIPTION=<directory>`. The directory must contain `urdf/`
with exactly one URDF and `meshes/` with its referenced meshes.

Resolution order is explicit CLI path, environment variable, source-tree
`src/brainco_description/revohuman_dv3_description`, then the ament-installed
share directory. An invalid explicit override is reported as an error.
