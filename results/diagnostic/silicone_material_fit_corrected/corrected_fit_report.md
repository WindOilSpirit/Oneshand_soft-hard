# Corrected Ecoflex 00-10 PhysX equivalent fit

No finger USD was modified. No material was written to the full hand model.

## Source formulas
- Neo-Hookean source uniaxial true stress: `sigma_true = mu*(lambda^2 - lambda^-1)`.
- Ogden source energy: `W=sum_i mu_i/alpha_i*(lambda_1^alpha_i + lambda_2^alpha_i + lambda_3^alpha_i - 3)`.
- Ogden source uniaxial true stress: `sigma_true=sum_i 2*mu_i*(lambda^(alpha_i-1)-lambda^(-(alpha_i/2+1)))`.

## Convention correction
The previous `2*mu/alpha^2` Ogden energy is marked `invalid_for_source_parameter_convention` for these source-paper coefficients.
Corrected Ogden `sigma_true(lambda=1)` = 0 Pa.
Corrected Ogden initial tangent = 76725 Pa.
Neo-Hookean initial tangent = 67920 Pa.

## Raw true-stress direct fits
- range_10_percent: E=11378.6 Pa, nu=0.49, NRMSE=0.8443, points=4
- range_20_percent: E=19056.3 Pa, nu=0.49, NRMSE=0.36211, points=8
- range_30_percent: E=19923.2 Pa, nu=0.49, NRMSE=0.18454, points=13
- range_50_percent: E=20310.2 Pa, nu=0.49, NRMSE=0.088944, points=21

## Ogden task-weighted fallback
- E=50068.1 Pa, nu=0.49, loss=0.189094
- compression/shear/tension NRMSE=0.54377/0.35353/0.13703
- compression_extrapolated_from_hyperelastic_model: true
- shear_extrapolated_from_hyperelastic_model: true

## Recommendation
Experimental model quality and PhysX projection error are reported separately. Ogden remains the source paper's primary material model; Neo-Hookean is only a small-strain baseline.
Recommended direct raw-data range: `range_30_percent`, E=19923.2 Pa, nu=0.49.
Debug stable pair: E=19949 Pa, nu=0.45.
