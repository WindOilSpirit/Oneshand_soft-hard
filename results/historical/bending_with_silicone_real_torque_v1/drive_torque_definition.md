# Drive Torque Definition

Date: 2026-07-18

## User-Requested Quantity

The required quantity is:

`joint angle -> actuator/drive torque required to rotate or hold the joint while the silicone shell exists in the simulation`

The silicone reaction force itself does not need to be reported as a separate measurement.

## Correct Interpretation

The silicone shell still has to transfer load to the rigid articulation. Otherwise it cannot affect the drive torque.

Therefore, the desired drive torque is the net joint-axis actuator load needed to satisfy the joint motion under all modeled loads, including the silicone shell.

## Isaac Sim Readout

For the current force-type angular drive, `get_dof_efforts()` reports externally commanded effort control values. It is zero in the current position-drive runs because the script uses:

`set_dof_position_targets(...)`

The usable articulation-side readout is:

`Articulation.get_dof_projected_joint_forces()`

This returns the joint force/torque projected onto each DOF motion axis. In a valid two-way coupled silicone simulation, this is the closest available per-joint torque signal for the requested quantity.

## Current Limitation

The currently stable `kinematic_boundary` silicone run is one-way:

- hard links drive selected silicone nodes
- silicone does not feed force back into the hard articulation

So its `get_dof_projected_joint_forces()` data is not a valid measurement of silicone-influenced drive torque.

## Required Next Modeling Step

To get the requested torque-vs-angle curve, the simulation needs one of these two-way load-transfer models:

1. A stable simplified/proxy soft-hard interface that lets silicone load the rigid links.
2. A reduced-order silicone torque model applied to the joints while the silicone shell remains present for geometry/state validation.

Raw rough zero-clearance contact and native attachment were already tested and rejected for this CAD because they caused t=0 instability.
