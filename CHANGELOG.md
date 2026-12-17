# Changelog

Notable Revo3 Vector retargeting changes are recorded here. Release numbers
refer to this repository and the Vector algorithm, not to driver or operator
console packages.

## [1.1.0] - 2026-12-17

### Added

- Capture per-operator, per-hand gesture windows against the May3 reference poses.
  Store raw frames and capture metadata locally; fit, inspect and evaluate
  YAML/JSON profiles with `retarget range capture|fit|show|eval`.
- Calibrate a 3D affine thumb-tip map and a finger-fan gain. Fit independent
  pinch-entry thresholds, thumb-tip corrections and MPR references for each
  of the four thumb–finger pairs.
- Add reference-guided thumb posture during opposition and a separate flat
  hand-to-large-C mapping from MANUS `ThumbMCPSpread` when available.
- Add a same-input baseline/calibrated comparison via `retarget compare`:
  offline HTML replay or a loopback-only live viewer, without robot output.
- Add the [implementation and operating guide](src/manus_revo3_vector_retarget/docs/range_calibration.md).

### Changed

- Rate-limit the per-frame pinch blend. As a pair closes, target a 0.3 mm
  fingertip-site gap (soft objective, not a measured gap) and reduce that finger's direction and reach penalties.
  Preserve the reference side spread while following that finger's own
  lateral movement.
- Fade the thumb-tip position penalty as the thumb opens, so position fitting
  does not suppress the large-C opening; retain direction tracking and blend in
  the open-thumb joint reference when available.
- Accept optional calibration files in live and hardware entry points and pass
  them separately for each side through launch and the Revo3 teleop script.
  Leaving the option empty keeps the original Vector path. Check the hand side
  and available May3 URDF fingerprint before using a profile.
### Fixed

- Keep large-C opening from being pulled back toward the closed-hand tip
  target. Apply May3-specific MPR signs and use each pinching finger’s own
  side-spread reference.

### Version metadata

- Update workspace and Vector package version metadata to 1.1.0. Keep the
  existing May3 models, hardware profiles and driver submodule pin.

## [1.0.0] - baseline

This is the original `develop` tree at `8e504fc`, before individual range
calibration. The workspace already reports 1.0.0 at this snapshot; legacy ROS
package metadata in that snapshot is unchanged.

### Added

- Integrated MANUS Vector retargeting with the May3 left and right models:
  full skeleton input, bone-length calibration, vector objective and MIT
  output (`f27566c`).
- Added fixed thumb-direction offset (`ee67b8b`) and a pinch-gated web opening
  bias with a fixed calibration axis and optional thumb-base smoothing
  (`8e504fc`).

### Changed

- Updated the Vector hardware acceleration default to 48 rad/s² (`6db184b`).

### Fixed

- Corrected May3 right- and left-hand MPR directions and simplified setup
  (`2b7ea71`, `ee67b8b`).

[1.1.0]: https://github.com/BrainCoTech/Revo-Retargeting/compare/v1.0.0...v1.1.0
[1.0.0]: https://github.com/BrainCoTech/Revo-Retargeting/tree/v1.0.0
