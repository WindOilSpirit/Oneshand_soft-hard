# v5j Damping and Kinematic Plate Validation

Scope: H00-style coupon only; no full finger, attachment, theta2, torque, friction/solver scan, render, or -30 deg experiment.

- S0 final velocity: `2.6858301509946614e-05` mm/s.
- S10 final velocity: `2.6858301509946614e-05` mm/s.
- S0/S10 fitted damping: `5.133555012534043` / `5.133555012534043` s^-1.
- settlingDamping path validated: `False`.
- ED curve max abs diffs: `{'ED0_vs_ED01': 0.0, 'ED0_vs_ED05': 0.0, 'ED01_vs_ED05': 0.0}`.
- elasticityDamping monotonic effect observed: `False`.
- elasticityDamping runtime path demonstrated: `False`.
- Plate kinematicEnabled/collisionEnabled: `None` / `None`.
- Max commanded/runtime plate position error: `None` mm.
- Plate AABB moved with runtime pose: `None`.
- First contact time: `None`.
- Max coupon length shortening: `None` mm.
- Max relative node deformation: `None` mm.
- Max penetration: `None` mm.
- Residual displacement after withdrawal: `None` mm.
- Direct node control executed/passed: `True` / `True`.
- Slow contact compression passed: `False`.
