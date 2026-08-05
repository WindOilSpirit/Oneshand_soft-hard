# Ecoflex 00-10 material v1

This is a first simulation material parameter set, not an experimentally completed calibration.

USD: `assets/hybrid_finger/usd/soft_hard_silicone_material_v1.usd`
Bound only to silicone prim: `/World/soft_hard_geometry/soft_hard_geometry/tn__aaa0ab9/tn__silicone_sheath1_aO`

## Parameters
- density: 1040.0 kg/m^3, source=lab_approximate_material_table
- youngsModulus: 55000.0 Pa, source=lab_approximate_material_table
- poissonsRatio: 0.41999998688697815, source=lab_approximate_material_table
- staticFriction: 1.0, source=estimated_initial_value
- dynamicFriction: 0.800000011920929, source=estimated_initial_value
- elasticityDamping: 0.10000000149011612 1/s, source=estimated_initial_value

Full grasp experiments are intentionally not run at this stage.
