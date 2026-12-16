# Simulation-only target. Enabled explicitly alongside NewtonGripperCommand.
# For measured state use the gated joint_states topic, never a command field.
std_msgs/Header header
# Normalized piston travel, 0 fully closed and 1 fully open.
# Nonfinite values and values outside [0, 1] are ignored.
float64 target_opening
