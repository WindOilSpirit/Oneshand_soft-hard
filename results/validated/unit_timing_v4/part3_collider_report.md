# part3 Mesh/Mesh_1 Collider Audit v4

- Source USD: `assets/hybrid_finger/usd/soft_hard_u1_mm_corrected_v4.usd`
- Mesh count checked: `2`
- Both currently have CollisionAPI in U1: `False` / `False`
- AABB overlap volume stage units^3: `668.2201704058375`
- AABB overlap / smaller AABB volume: `1.0`
- Geometry hashes equal: `False`

Conclusion: Mesh and Mesh_1 are not byte-identical by world geometry hash. Their AABBs overlap partially, but this audit cannot prove duplicate solid volume because surface volume is not trusted. In U1 no collider is enabled for either mesh, so no duplicate active part3 collider exists in the corrected no-contact baseline.
