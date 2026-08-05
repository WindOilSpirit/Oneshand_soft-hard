# Validation Summary

- `python -m compileall scripts`: PASS.
- USD open/dependency audit with Isaac Sim conda Python: PASS, 89 USD files, 0 missing dependencies, 0 open errors.
- JSON/CSV/MD readability audit: PASS, 211 retained JSON/CSV/MD files parsed/read successfully.
- exact-step short run in `/tmp/hybrid_finger_handoff_validation`: PASS.
- H00 coupon rebuild/open short run in `/tmp/hybrid_finger_handoff_validation`: PASS.
- G03 prismatic drive short run in `/tmp/hybrid_finger_handoff_validation`: PASS.
- Rigid theta2 fallback retained numeric records/USD readability: PASS.
- Rigid theta2 full entry script currently writes `run_error.json` under Isaac Sim 6.0.1 because the articulation tensor view is not discovered; this is retained as a known limitation, and the result is treated only as partial/diagnostic.
