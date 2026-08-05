# v5l Damping Collision and Prismatic Plate Validation

Scope: no full finger, no attachment, no theta2, no torque calibration, no -30 deg experiment, no friction/solver scan, no CPU Tensor fallback.

- DC0 collided: `True`; max penetration `1.5114119052886963` mm.
- DC1 collided: `False`; max penetration `4.000149488449097` mm.
- DC2 collided: `False`; max penetration `4.000149488449097` mm.
- PhysxBaseDeformableBodyAPI breaks collision: `True`.
- Current settling damping allowed for contact model: `False`.
- MovingPlate mass/inertia: `{'volume_mm3': 3000.0, 'mass_kg': 0.0037500000000000003, 'Ixx_kg_mm2': 0.28250000000000003, 'Iyy_kg_mm2': 1.0625000000000002, 'Izz_kg_mm2': 0.7825000000000001}`.
- Prismatic Joint axis: `Y`.
- Free motion selected attempt: `attempt3`; max tracking error `0.8` mm.
- Free motion actual total displacement: `0.0` mm.
- Free motion return residual error: `0.0` mm.
- Compression ran: `False`; passed `None`.
- First contact time: `None` s.
- Max coupon length shortening: `None` mm.
- Max relative node deformation: `None` mm.
- Max penetration: `None` mm.
- Tet flipped: `None`.
- Withdraw residual deformation: `None` mm.
