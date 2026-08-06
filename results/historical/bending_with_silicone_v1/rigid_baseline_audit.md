# Rigid bending baseline audit

Status: `physical_rigid_bending_baseline_available`.

Only candidate script found: `scripts/experiments/render_soft_hard_bending_videos.py`.

The script is a kinematic rendering script. It hides silicone, computes approximate pivots from bounding-box centers, directly writes xform matrices for `part3`, `part2`, and `part1`, and renders frames/videos with Replicator.

No PhysX joint prims were found in the original geometry, visual, or material USD files.

A new hard-only PhysX kinematic rigid trajectory baseline has now been created and validated for trajectory reuse.

Existing render outputs:
- theta1_plus_30deg_mp4: `renders/hybrid_finger_bending/theta1_plus_30deg/theta1_plus_30deg.mp4`
- theta2_theta3_plus_20deg_mp4: `renders/hybrid_finger_bending/theta2_theta3_plus_20deg/theta2_theta3_plus_20deg.mp4`
- theta1_frames: `renders/hybrid_finger_bending/theta1_plus_30deg/frames`
- theta2_theta3_frames: `renders/hybrid_finger_bending/theta2_theta3_plus_20deg/frames`

Physical baseline script: `scripts/experiments/run_rigid_bending_sim_v1.py`

Physical baseline USD: `assets/hybrid_finger/usd/soft_hard_rigid_bending_sim_v1.usd`

Max joint trajectory error: `0.0` rad.

`full_grasp_experiment_run` remains `false`.
