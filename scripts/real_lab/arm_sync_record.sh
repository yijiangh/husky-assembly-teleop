#!/bin/bash
# Record Cindy's two arms on the robot until Ctrl-C:  arm_sync_record.sh <name> [scaling]
# With "scaling" only the speed scaling (small, for many motions); without it also the joint states and when each
# arm's controller took its goals.
ns=/a200_0806
topics=()
for arm in left_ur5e right_ur5e; do
    topics+=("$ns/$arm/speed_scaling_state_broadcaster/speed_scaling")
    [ "${2:-}" = scaling ] && continue
    topics+=("$ns/$arm/joint_states"
             "$ns/$arm/scaled_joint_trajectory_controller/follow_joint_trajectory/_action/status")
done
mkdir -p ~/arm_sync_bags && cd ~/arm_sync_bags
exec ros2 bag record --include-hidden-topics -o "${1:?a name}_$(date +%H%M%S)" "${topics[@]}"
