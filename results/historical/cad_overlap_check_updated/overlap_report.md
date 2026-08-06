# Updated CAD Overlap Check

- Converted check USD: `results/cad_overlap_check_updated/soft_hard_geometry_overlap_check.usd`
- Stage metersPerUnit: `0.001`
- Overlap detected: `False`
- Likely overlapping hard parts: `none`

## Meshes
### base
- prims: `/soft_hard_geometry_overlap_check/soft_hard_geometry_overlap_check/tn__aaa0ab9/tn__part51_f9/Mesh`
- vertices / triangles: `4712 / 8456`
- watertight: `False`
- bounds size m: `[0.02, 0.020084934234619142, 0.06372607421875]`
- bodies: `15`

### part1
- prims: `/soft_hard_geometry_overlap_check/soft_hard_geometry_overlap_check/tn__aaa0ab9/tn__part1_A1_eC/Mesh`
- vertices / triangles: `3443 / 4796`
- watertight: `False`
- bounds size m: `[0.024204620142362607, 0.011000000000000001, 0.0276322236110592]`
- bodies: `52`

### part2
- prims: `/soft_hard_geometry_overlap_check/soft_hard_geometry_overlap_check/tn__aaa0ab9/tn__part21_f9/Mesh`
- vertices / triangles: `3994 / 4953`
- watertight: `False`
- bounds size m: `[0.032542445420544464, 0.011000000000000034, 0.03845431918817279]`
- bodies: `52`

### part3
- prims: `/soft_hard_geometry_overlap_check/soft_hard_geometry_overlap_check/tn__aaa0ab9/tn__part31_f9/Mesh, /soft_hard_geometry_overlap_check/soft_hard_geometry_overlap_check/tn__aaa0ab9/tn__part31_f9/Mesh_1`
- vertices / triangles: `3542 / 4129`
- watertight: `False`
- bounds size m: `[0.026016353762438594, 0.012000000000000002, 0.04796710525119899]`
- bodies: `68`

### part4
- prims: `/soft_hard_geometry_overlap_check/soft_hard_geometry_overlap_check/tn__aaa0ab9/tn__part41_f9/Mesh`
- vertices / triangles: `3150 / 3357`
- watertight: `False`
- bounds size m: `[0.020000883102416992, 0.015996254920959473, 0.029927019119262696]`
- bodies: `87`

### silicone_sheath
- prims: `/soft_hard_geometry_overlap_check/soft_hard_geometry_overlap_check/tn__aaa0ab9/tn__silicone_sheath1_aO/Mesh`
- vertices / triangles: `3618 / 4157`
- watertight: `False`
- bounds size m: `[0.067705322265625, 0.026000000000000002, 0.11185415649414063]`
- bodies: `141`

## Pair Results
### silicone_sheath vs base
- likely_solid_overlap: `False`
- AABB overlap dims m: `[0.02, 0.020084934234619142, 0.024619580268859863]`
- silicone vertices/samples inside hard: `0 / 0`
- hard vertices/samples inside silicone: `0 / 0`
- hard→silicone sample distance: `{'min_m': 0.0, 'p05_m': 8.673617379884035e-19, 'mean_m': 0.015510275084264698}`
- silicone→hard sample distance: `{'min_m': 0.0, 'p05_m': 3.017553743228142e-05, 'mean_m': 0.035730753779180495}`

### silicone_sheath vs part1
- likely_solid_overlap: `False`
- AABB overlap dims m: `[0.024204620142362607, 0.011000000000000001, 0.026492417972539123]`
- silicone vertices/samples inside hard: `0 / 0`
- hard vertices/samples inside silicone: `0 / 0`
- hard→silicone sample distance: `{'min_m': 5.811323644522304e-17, 'p05_m': 5.984795992119984e-17, 'mean_m': 0.0010304941015360258}`
- silicone→hard sample distance: `{'min_m': 1.7191587169792484e-10, 'p05_m': 0.0018164538465843478, 'mean_m': 0.04109789908065966}`

### silicone_sheath vs part2
- likely_solid_overlap: `False`
- AABB overlap dims m: `[0.032542445420544464, 0.011000000000000034, 0.03845431918817279]`
- silicone vertices/samples inside hard: `0 / 0`
- hard vertices/samples inside silicone: `0 / 0`
- hard→silicone sample distance: `{'min_m': 3.3005365091058e-17, 'p05_m': 4.336808689942018e-17, 'mean_m': 0.0013296331934377426}`
- silicone→hard sample distance: `{'min_m': 3.2959746043559335e-17, 'p05_m': 1.4800268551588082e-06, 'mean_m': 0.021079761341247297}`

### silicone_sheath vs part3
- likely_solid_overlap: `False`
- AABB overlap dims m: `[0.026016353762438594, 0.012000000000000002, 0.04796710525119899]`
- silicone vertices/samples inside hard: `0 / 0`
- hard vertices/samples inside silicone: `0 / 0`
- hard→silicone sample distance: `{'min_m': 5.421010862427522e-19, 'p05_m': 1.3004617727621214e-17, 'mean_m': 0.0015996177388893057}`
- silicone→hard sample distance: `{'min_m': 0.0, 'p05_m': 1.2665691638360934e-09, 'mean_m': 0.014269466528175375}`

### silicone_sheath vs part4
- likely_solid_overlap: `False`
- AABB overlap dims m: `[0.020000883102416992, 0.015996254920959473, 0.029927019119262696]`
- silicone vertices/samples inside hard: `0 / 0`
- hard vertices/samples inside silicone: `0 / 0`
- hard→silicone sample distance: `{'min_m': 0.0, 'p05_m': 8.673617379884035e-19, 'mean_m': 0.0014044599422753455}`
- silicone→hard sample distance: `{'min_m': 0.0, 'p05_m': 2.2474001745659768e-05, 'mean_m': 0.024591133795232097}`

## Notes
- AABB overlap alone is not treated as solid overlap because the silicone sheath can surround hardware.
- The strongest mesh-only overlap signal is silicone surface samples or vertices inside a hard solid.
- Watertight USD meshes are required for exact inside/outside tests; otherwise the report records the limitation.
