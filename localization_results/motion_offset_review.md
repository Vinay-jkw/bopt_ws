# Motion offset and wobble review — 2026-10-30

Physical cause remains unconfirmed without a run recording.

Changes:
- Disabled experimental sideways odometry by default. Gyro/model disagreement is not a lateral slip measurement. A 0.01 rad/s gyro discrepancy previously injected about 0.014 m/s lateral velocity.
- Used midpoint heading for translation integration during turns.
- Rejected partial/non-finite wheel-position samples; added wheel-yaw fallback after 0.2 seconds without fresh gyro feedback (receipt time).
- Added the zero lateral velocity constraint to the EKF. This assumes base_footprint at the load-wheel axle with no sideways sliding. Keep lateral_velocity_scale at zero with this configuration.
- Fixed steering interlock: stop above 0.15 rad error, release only after continuously remaining within 0.03 rad for steering_delay.
- Invalid commands no longer refresh the command watchdog.

Validation: synthetic ROS regression passes; bopt_controller and bopt_localization build successfully. No robot motion was tested.

Remaining checks:
- Confirmed single-robot entry point: ros2 launch bopt_description simulation.launch.py. Its controller launch now enables an additional odometry speed output on byd/wheel_velocity, alongside wheel_velocity, to supply NMPC dynamic lookahead. The path follower is launched separately; simulation starts the NMPC command bridge only.
- Nearest-neighbor lookup-table steering can jump between cells. Record steering commands before deciding whether interpolation or tuning is needed.
- Several legacy controllers exist; confirm the active executable and launch command.

After restarting affected nodes, repeat straight and curved paths at low speed. Record current_pose, odom, odometry/filtered, imu/corrected, joint_states, velocity, steering_angle, wheel_velocity, byd/wheel_velocity, tf and tf_static in the robot namespace. Compare commanded/actual steering, gyro yaw, cross-track error and localization jumps at wobble locations. Check physical steering zero and wheel alignment if straight motion remains biased.
