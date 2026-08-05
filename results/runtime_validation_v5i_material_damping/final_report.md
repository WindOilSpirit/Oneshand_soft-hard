# v5i Ecoflex Material and Damping Validation

## Scope

Official H00-style coupon only. Full finger, attachment, theta2, torque, -30 deg bending, friction scans, solver scans, and formal rendering were not run.

## Material Readback

- density: stage=`1.040000029206567e-06`, SI=`1040.000029206567`, authored=`True`.
- youngsModulus: stage=`55.0`, SI=`55000.0`, authored=`True`.
- poissonsRatio: stage=`0.41999998688697815`, SI=`0.41999998688697815`, authored=`True`.
- elasticityDamping: stage=`0.10000000149011612`, SI=`0.10000000149011612`, authored=`True`.
- linearDamping: stage=`0.0`, SI=`0.0`, authored=`True`.
- settlingDamping: stage=`0.0`, SI=`0.0`, authored=`True`.
- settlingThreshold: stage=`0.0`, SI=`0.0`, authored=`True`.
- sleepThreshold: stage=`0.0`, SI=`0.0`, authored=`True`.
- Material binding path: `/World/Materials/Ecoflex_v5i`.
- Runtime material view: `{'available': True, 'class': 'isaacsim.core.experimental.materials.VolumeDeformableMaterial', 'values': {'get_densities': [[1.040000029206567e-06]], 'get_youngs_moduli': [[55.0]], 'get_poissons_ratios': [[0.41999998688697815]]}, 'errors': []}`.

## Relaxation

- D0 residual 1.0 s: `0.00017023086547851562` mm, peak count: `24`, max speed: `104.41687756405388` mm/s.
- D1 residual 1.0 s: `0.00017023086547851562` mm, decay ratio: `0.5307632686797089`, max speed: `104.41687756405388` mm/s.
- D2 residual 1.0 s: `0.00017023086547851562` mm, decay ratio: `0.5307632686797089`, max speed: `104.41687756405388` mm/s.

## Young's Modulus Sensitivity

- E_half estimated frequency: `50.000000000000014` Hz.
- E_target estimated frequency: `71.4285714285714` Hz.
- E_double estimated frequency: `83.33333333333331` Hz.
- Frequency monotonic with E: `True`.

## Volume

- Max volume change D0/D1/D2 percent: `0.9999974568684844` / `0.9999974568684844` / `0.9999974568684844`.
- Negative Tet volume any case: `False`.

## Slow Compression

- Effective shape change: `False`.
- Contact start signed gap: `0.0` mm.
- Maximum penetration: `0.29999999999999716` mm.
- Residual displacement after withdrawal: `0.0` mm.
- Recovered toward rest: `False`.

## Interpretation Boundary

These results are qualitative checks of authoring, readback, damping separation, E sensitivity, finite volume behavior, and slow-contact stability. They do not quantitatively validate real Ecoflex E, real viscoelastic damping, calibrated contact force, or suitability of a 5-Tet mesh for formal full-finger quantitative analysis.
