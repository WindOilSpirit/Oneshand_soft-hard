# v5m Minimal Prismatic Drive Validation

Scope: no coupon, no deformable, no attachment, no full finger, no contact, no kinematic target, no CPU Tensor fallback.

- v5l DriveAPI instances: `['linear']`.
- v5l appliedSchemas contains PhysicsDriveAPI:linear: `True`.
- v5l limits: lower `-0.05000000074505806`, upper `1.100000023841858`.
- v5l body0/body1 targets: `['/World/PlateBase']` / `['/World/MovingPlate']`.
- G00 displacement: `[0.0, 0.9999942521099001, 0.0]`; passed `True`.
- G01 Y displacement: `0.9959997017867863`; XZ max `1.1920923981278975e-07`; rotation max `0.0`; passed `True`.
- G02 final joint position: `0.7999308109283447`; final error `-6.918907165531785e-05`; passed `True`.
- G03 total displacement: `0.7999993562698364`; max tracking error `0.01718504040840041`; residual `3.1679043876242326e-29`; passed `True`.
- G04 total displacement: `0.7999993562698364`; max tracking error `0.01718504040840041`; passed `True`.
- First failed layer: `None`; root cause: `none`.
