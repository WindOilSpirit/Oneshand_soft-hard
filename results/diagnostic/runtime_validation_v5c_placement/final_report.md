# v5c Coupon/Plate Placement

- Yellow markers are the 8 Warp simulation nodes: `True`.
- Tensor coordinate interpretation: `runtime solver coordinates / other`.
- Old gap source: old bottom plate was authored near USD local coupon points, while Warp tensor nodes are in runtime solver coordinates offset along upAxis; v5b also reused old plate AABB after tensor initialization.
- Pre-physics gap after Tensor placement: `1.0` mm.
- Placement passed 0.5-1.5 mm gate: `True`.
- Impact ran: `True`.
- Initial velocity readback along impact axis: `-0.05` m/s.
- Theoretical contact time: `0.02` s.
- First near/contact time: `None` s.
- Maximum penetration: `0.0` mm.
- Finite deformation: `True`.

## Files
- coordinate_readback: `results/diagnostic/runtime_validation_v5c_placement/coordinate_readback.json`
- placement_attempts: `results/diagnostic/runtime_validation_v5c_placement/placement_attempts.csv`
- pre_physics_placement: `results/diagnostic/runtime_validation_v5c_placement/pre_physics_placement.png`
- trajectory: `results/diagnostic/runtime_validation_v5c_placement/trajectory.csv`
