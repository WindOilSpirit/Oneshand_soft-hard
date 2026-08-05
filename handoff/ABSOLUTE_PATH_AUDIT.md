# Absolute Path Audit

## Fixed

- Replaced Python `PROJECT = Path("/root/autodl-tmp/hybrid_finger_sim")` with `HYBRID_FINGER_SIM_ROOT` fallback logic.
- Rewrote project-internal USD references from absolute paths to relative asset paths using USD/Sdf APIs.
- Rewrote project-internal paths in JSON/YAML/text records to relative paths where practical.

## Unfixed

- Environment manifests intentionally include source machine paths such as conda prefix and Isaac Sim package locations.
- `USD_DEPENDENCIES.json` includes audit-time absolute identifiers for traceability, with `missing_count=0`.

## Executable Script/Config References

No `/root` or `/root/autodl-tmp` references remain in retained scripts/configs.
