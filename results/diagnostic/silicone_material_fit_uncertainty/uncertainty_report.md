# Ecoflex 00-10 low-strain uncertainty audit

Specimen area: 0.18 cm^2 = 1.8e-05 m^2.
Small-load worst-case error: 0.25 N.
Stress uncertainty estimate: 13888.9 Pa.

This is a worst-case estimate from the instrument/paper specification, not a measured random-noise value at every data point.

First measured true strain is 0.04361; first measured true stress is -1358.24 Pa.

## Zeroing sensitivity
- lambda_1.10: E range 11378.6..52462.1 Pa, max/min=4.61, status=low_confidence_due_to_offset_and_measurement_resolution
- lambda_1.20: E range 19056.3..36302.7 Pa, max/min=1.91, status=low_confidence_due_to_offset_and_measurement_resolution
- lambda_1.30: E range 19923.2..32714.6 Pa, max/min=1.64, status=low_confidence_due_to_offset_and_measurement_resolution
- lambda_1.50: E range 20310.2..28087.6 Pa, max/min=1.38, status=low_confidence_due_to_offset_and_measurement_resolution

`E=19923 Pa` is an apparent low-strain fit and is not a final material parameter.
The first stability-test candidate remains `E=50000 Pa, nu=0.45`; this is not a completed material calibration.
