# Silicone hyperelastic to PhysX equivalent fit

No finger USD was modified. No Isaac Sim, PhysX, Conda, NVIDIA or system package was modified.

## Isaac Sim interface check
Schema/API check log: `logs/material_fit/isaacsim_deformable_schema_check.log`

The local public USD/Python interface exposes Young's modulus, Poisson's ratio, density, static/dynamic friction, elasticity damping, and surface-deformable stiffness/damping fields. No public hyperelastic coefficient entry point was found.

## Implemented source formulas
- `neo_hookean`: W = mu/2 * (I1_bar - 3). Original config convention field: `must_be_explicitly_defined`.
- `mooney_rivlin`: W = C10*(I1_bar - 3) + C01*(I2_bar - 3) + C20*(I1_bar - 3)^2. Original config convention field: `must_be_explicitly_defined`.
- `yeoh`: W = C1*(I1_bar - 3) + C2*(I1_bar - 3)^2 + C3*(I1_bar - 3)^3. Original config convention field: `must_be_explicitly_defined`.
- `ogden`: W = sum_i 2*mu_i/alpha_i^2 * (lambda_bar_1^alpha_i + lambda_bar_2^alpha_i + lambda_bar_3^alpha_i - 3). Original config convention field: `must_be_explicitly_defined`.

## Fit summary
- neo_hookean Fit A: E=68225.1 Pa, nu=0.49, loss=0.00259686, compression NRMSE=0.05146, shear NRMSE=0.03108, tension NRMSE=0.0701
- neo_hookean Fit B: E=68212.9 Pa, nu=0.49499, loss=0.00230268, compression NRMSE=0.04782, shear NRMSE=0.02759, tension NRMSE=0.06822
- neo_hookean Fit C: E=68182 Pa, nu=0.45, loss=0.0064277, compression NRMSE=0.0897, shear NRMSE=0.05836, tension NRMSE=0.08316
- mooney_rivlin Fit A: E=1000 Pa, nu=0.49, loss=1.00606, compression NRMSE=1.002, shear NRMSE=1.003, tension NRMSE=1.005
- mooney_rivlin Fit B: E=1000 Pa, nu=0.49499, loss=1.00605, compression NRMSE=1.002, shear NRMSE=1.003, tension NRMSE=1.005
- mooney_rivlin Fit C: E=1000 Pa, nu=0.45, loss=1.00607, compression NRMSE=1.002, shear NRMSE=1.003, tension NRMSE=1.005
- yeoh Fit A: E=32386.9 Pa, nu=0.49, loss=0.149095, compression NRMSE=0.4144, shear NRMSE=0.3355, tension NRMSE=0.3838
- yeoh Fit B: E=32430.2 Pa, nu=0.49499, loss=0.147877, compression NRMSE=0.4117, shear NRMSE=0.335, tension NRMSE=0.3839
- yeoh Fit C: E=31989.8 Pa, nu=0.45, loss=0.159711, compression NRMSE=0.4379, shear NRMSE=0.3402, tension NRMSE=0.3815
- ogden Fit A: E=53072.4 Pa, nu=0.49, loss=0.0056475, compression NRMSE=0.07617, shear NRMSE=0.0411, tension NRMSE=0.1058
- ogden Fit B: E=53073.3 Pa, nu=0.49499, loss=0.00522261, compression NRMSE=0.07245, shear NRMSE=0.03786, tension NRMSE=0.1041
- ogden Fit C: E=52958.5 Pa, nu=0.45, loss=0.0104672, compression NRMSE=0.1129, shear NRMSE=0.06656, tension NRMSE=0.1177

## Ranking

1. neo_hookean: Fit B loss=0.00230268, E=68212.9 Pa, nu=0.49499
2. ogden: Fit B loss=0.00522261, E=53073.3 Pa, nu=0.49499
3. yeoh: Fit B loss=0.147877, E=32430.2 Pa, nu=0.49499
4. mooney_rivlin: Fit B loss=1.00605, E=1000 Pa, nu=0.49499

## Sensitivity
- small neo_hookean Fit B: E=68094.2 Pa, nu=0.456005, loss=0.00240278, compression/shear/tension NRMSE=0.05148/0.04003/0.05462
- small mooney_rivlin Fit B: E=1000 Pa, nu=0.49499, loss=1.0062, compression/shear/tension NRMSE=1.003/1.003/1.004
- small yeoh Fit B: E=16646.1 Pa, nu=0.45612, loss=0.103089, compression/shear/tension NRMSE=0.3524/0.2989/0.2664
- small ogden Fit B: E=53223.5 Pa, nu=0.456005, loss=0.00421832, compression/shear/tension NRMSE=0.06808/0.04511/0.08031
- recommended neo_hookean Fit B: E=68212.9 Pa, nu=0.49499, loss=0.00230268, compression/shear/tension NRMSE=0.04782/0.02759/0.06822
- recommended mooney_rivlin Fit B: E=1000 Pa, nu=0.49499, loss=1.00605, compression/shear/tension NRMSE=1.002/1.003/1.005
- recommended yeoh Fit B: E=32430.2 Pa, nu=0.49499, loss=0.147877, compression/shear/tension NRMSE=0.4117/0.335/0.3839
- recommended ogden Fit B: E=53073.3 Pa, nu=0.49499, loss=0.00522261, compression/shear/tension NRMSE=0.07245/0.03786/0.1041
- broad neo_hookean Fit B: E=67481.4 Pa, nu=0.49499, loss=0.00460108, compression/shear/tension NRMSE=0.06705/0.03534/0.09947
- broad mooney_rivlin Fit B: E=1000 Pa, nu=0.478641, loss=1.00616, compression/shear/tension NRMSE=1.002/1.003/1.006
- broad yeoh Fit B: E=61570.8 Pa, nu=0.49499, loss=0.162035, compression/shear/tension NRMSE=0.424/0.3913/0.3621
- broad ogden Fit B: E=51802 Pa, nu=0.49499, loss=0.0106264, compression/shear/tension NRMSE=0.1027/0.04703/0.1531

## Recommendation
Recommended source model: `neo_hookean`.
Recommended Young's modulus: `68212.946` Pa.
Recommended Poisson's ratio: `0.494990232`.
Numerically stable debug pair: E=`68181.9864` Pa, nu=`0.45`.

## Parameters still requiring experiment
- density
- static friction
- dynamic friction
- elasticity damping
- final component-level indentation calibration
