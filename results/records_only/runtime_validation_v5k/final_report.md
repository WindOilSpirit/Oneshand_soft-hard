# v5k Legacy Damping and Kinematic Target Validation

Scope: no coupon-plate contact, no full finger, no attachment, no theta2, no torque, no -30 deg experiment.

- H00 body appliedSchemas: `['OmniPhysicsDeformableBodyAPI', 'OmniPhysicsBodyAPI', 'OmniPhysicsVolumeDeformableSimAPI', 'PhysicsCollisionAPI', 'MaterialBindingAPI']`.
- H00 material appliedSchemas: `['OmniPhysicsDeformableMaterialAPI', 'OmniPhysicsBaseMaterialAPI']`.
- Legacy body damping attrs exist: `{'physxDeformable:vertexVelocityDamping': {'exists_on_prim': False, 'authored': False, 'composed': None, 'fallback': None}, 'physxDeformable:sleepDamping': {'exists_on_prim': False, 'authored': False, 'composed': None, 'fallback': None}, 'physxDeformable:settlingThreshold': {'exists_on_prim': False, 'authored': False, 'composed': None, 'fallback': None}, 'physxDeformable:sleepThreshold': {'exists_on_prim': False, 'authored': False, 'composed': None, 'fallback': None}}`.
- Current body damping attrs exist: `{'physxDeformableBody:linearDamping': {'exists_on_prim': False, 'authored': False, 'composed': None, 'fallback': None}, 'physxDeformableBody:settlingDamping': {'exists_on_prim': False, 'authored': False, 'composed': None, 'fallback': None}, 'physxDeformableBody:settlingThreshold': {'exists_on_prim': False, 'authored': False, 'composed': None, 'fallback': None}, 'physxDeformableBody:sleepThreshold': {'exists_on_prim': False, 'authored': False, 'composed': None, 'fallback': None}}`.
- B_L0/B_L10 final velocity: `2.6858301509946614e-05` / `2.6858301509946614e-05` mm/s.
- B_L0/B_L10 fitted damping: `5.133555012534043` / `5.133555012534043` s^-1.
- B_C0/B_C10 final velocity: `-0.047747047152370214` / `-2.271313834967259e-05` mm/s.
- B_C0/B_C10 fitted damping: `-4.436537227336296e-09` / `6.685016745793891` s^-1.
- Legacy material curve max abs diff: `0.0` mm.
- Current material curve max abs diff: `0.0` mm.
- Validated damping schema paths: `['current_body']`.
- Kinematic rigid view check/count: `True` / `1`.
- set_kinematic_targets success: `False`.
- Commanded/runtime max position error: `None` mm.
- Runtime Box total displacement: `None` mm.
- Direct-node actual compression: `0.29998779296875` mm.
- Release node counts before/after/after-step: `{'kinematic': 8, 'dynamic': 0}` / `{'kinematic': 4, 'dynamic': 4}` / `{'kinematic': 4, 'dynamic': 4}`.
- Release recovered toward rest: `False`.
- Residual displacement: `-0.29998779296875` mm.
