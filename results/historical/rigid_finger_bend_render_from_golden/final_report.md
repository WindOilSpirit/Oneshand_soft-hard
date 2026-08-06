# Rigid Finger Bend Render From Golden

## Golden baseline
- script: `scripts/experiments/run_single_finger_bend_torque.py`
- working USD: `results/validated/single_finger_bend_torque/single_finger_bend_torque_scene_rigid_fallback.usd`
- previous final angle: `-29.9972721743` deg

## This run
- golden_pipeline_reused: `True`
- golden_baseline_reproduced: `True`
- USD: `results/validated/single_finger_bend_torque/single_finger_bend_torque_scene_rigid_fallback.usd`
- Working USD: `results/rigid_finger_bend_render_from_golden/rigid_finger_bend_render_scene.usd`
- data rows: `1751`
- articulation DOF count: `3`
- all DOF names: `['theta1_part3_to_part4', 'theta2_part2_to_part3', 'theta3_part1_to_part2']`
- driven DOF: `theta2_part2_to_part3` index `1`, axis `Z`
- final actual theta2: `-29.9972721743` deg
- nan_or_inf_detected: `False`
- silicone_prim_count: `5`
- deformable_body_count: `0`
- attachment_count: `0`
- pingpong_absent: `True`
- duplicate_rigid_body_name_detected: `False`
- rigid_structure_visually_connected: `True`
- same_working_usd_for_all_frames: `True`
- same_physics_run_for_all_frames: `True`
- physx_runtime_state_rendered: `True`
- manual_visual_pose_correction: `False`
- corrected_visual_gate_used: `False`

## Render frames
- initial: `results/rigid_finger_bend_render_from_golden/theta2_000_initial_physics.png`
- mid: `results/rigid_finger_bend_render_from_golden/theta2_minus15_mid_physics.png`
- final: `results/rigid_finger_bend_render_from_golden/theta2_minus30_final_physics.png`
- capture metadata: `{'initial': {'path': 'results/rigid_finger_bend_render_from_golden/theta2_000_initial_physics.png', 'local_step': 0, 'physics_step': 253, 'simulation_time_before_render': 0.506, 'simulation_time_after_render': 0.506, 'actual_theta2_before_render_deg': 0.0, 'actual_theta2_after_render_deg': 0.0, 'render_time_delta_s': 0.0, 'actual_theta2_delta_during_render_deg': 0.0}, 'mid': {'path': 'results/rigid_finger_bend_render_from_golden/theta2_minus15_mid_physics.png', 'local_step': 800, 'physics_step': 1053, 'simulation_time_before_render': 2.106, 'simulation_time_after_render': 2.106, 'actual_theta2_before_render_deg': -15.028738438345856, 'actual_theta2_after_render_deg': -15.028738438345856, 'render_time_delta_s': 0.0, 'actual_theta2_delta_during_render_deg': 0.0}, 'final': {'path': 'results/rigid_finger_bend_render_from_golden/theta2_minus30_final_physics.png', 'local_step': 1750, 'physics_step': 2003, 'simulation_time_before_render': 4.006, 'simulation_time_after_render': 4.006, 'actual_theta2_before_render_deg': -29.997272174252636, 'actual_theta2_after_render_deg': -29.997272174252636, 'render_time_delta_s': 0.0, 'actual_theta2_delta_during_render_deg': 0.0}}`

## Outputs
- CSV: `results/rigid_finger_bend_render_from_golden/rigid_bend_angles.csv`
- angle plot: `results/rigid_finger_bend_render_from_golden/angle_vs_time.png`
- summary: `results/rigid_finger_bend_render_from_golden/summary.json`
- report: `results/rigid_finger_bend_render_from_golden/final_report.md`

## Notes
- silicone_physics_enabled: `False`
- torque API: `Articulation.get_dof_projected_joint_forces`
- No manual rigid-body transform edits were made for rendering.
