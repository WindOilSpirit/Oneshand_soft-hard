# Single Finger Bend Torque With Silicone

## Conclusion

This run completed the theta2 torque measurement numerically, but it should not be treated as a fully valid corrected silicone experiment.

The corrected visual gate frames show the intended silicone-over-hardware appearance, but the direct render of the final working USD's physical deformable silicone mesh is still visually incorrect. The physical silicone mesh appears visibly deformed/misaligned in the direct working-scene render, so the run does not fully satisfy the requirement that the final simulated scene itself render close to the correct reference image.

## Numeric Run Status

- Numeric simulation status: completed
- Driven joint: `theta2_part2_to_part3`
- Target trajectory: `0 deg` to `-30 deg`, then `0.5 s` hold
- Final theta2 angle: `-29.9972721743 deg`
- Peak absolute torque: `5.39862327576e-05 N m`
- Final torque: `-3.38304182515e-09 N m`
- Hold mean torque: `2.910844929879077e-06 N m`
- NaN / Inf detected: `False`
- At least one nonzero torque value: `True`
- Torque API: `Articulation.get_dof_projected_joint_forces`
- Torque conversion: `torque_Nm = torque_raw_stage_units * 1.0e-6`

## Render Gate Status

- Corrected visual gate initial frame: passed visually
- Corrected visual gate final frame: passed visually
- Direct render of final working USD physical silicone: failed visually

The direct physical render failure is the limiting issue. The corrected visual gate images are useful for showing the intended geometry relationship, but they are not proof that the physical deformable silicone in the final working USD is visually correct.

## Scene Changes

- Removed ping-pong ball prims.
- Removed old silicone attachments / attachment masks.
- Hid the duplicate visual silicone in the working USD to avoid double silicone rendering.
- Replaced old moving-link silicone attachments with one proximal root attachment to fixed `part4`.

The attachment change was minimal, but it did not fully fix the physical deformable mesh's direct rendered appearance.

## Output Files

- Working USD: `results/validated/single_finger_bend_torque_with_silicone/single_finger_bend_with_silicone_scene.usd`
- Torque CSV: `results/validated/single_finger_bend_torque_with_silicone/single_bend_torque_with_silicone.csv`
- Summary JSON: `results/validated/single_finger_bend_torque_with_silicone/summary.json`
- Torque plot: `results/validated/single_finger_bend_torque_with_silicone/torque_vs_time.png`
- Corrected visual initial frame: `results/validated/single_finger_bend_torque_with_silicone/render_gate_corrected_visual/theta2_000_initial.png`
- Corrected visual final frame: `results/validated/single_finger_bend_torque_with_silicone/render_gate_corrected_visual/theta2_minus30_final.png`
- Direct working-scene initial frame, failed visual check: `results/validated/single_finger_bend_torque_with_silicone/render_formal_gate_frames/formal_initial_theta2_000.png`
- Direct working-scene final frame, failed visual check: `results/validated/single_finger_bend_torque_with_silicone/render_formal_gate_frames/formal_final_theta2_minus30.png`

## Final Assessment

The numeric torque CSV is complete and finite, but the final physical scene render is not acceptable. This experiment should be marked as numerically completed but visually invalid for the corrected with-silicone objective.

Isaac Sim仿真关节力矩读数，未经独立力矩标定。
