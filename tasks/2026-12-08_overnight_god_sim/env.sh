# The birrt_sim fake lab's ROS environment (domain 76, its own router). Source it.
export FAKE_LAB_HOME=$HOME/husky_fake_lab_birrt FAKE_LAB_DOMAIN=76 FAKE_LAB_PORT=8096 FAKE_LAB_REMOTE=8098 FAKE_LAB_SESSION=birrt_sim
export FAKE_LAB_PROCESS=data_design_study/261207_sides_and_move_fix FAKE_LAB_OVERLAY=/home/jakob/ra/workspace/overlays/birrt-guide/install
source /home/jakob/ra/workspace/worktrees/birrt-guide/scripts/fake_lab/env.sh > /dev/null 2>&1
[ "$ROS_DOMAIN_ID" = 76 ] || { echo "not domain 76: refusing" >&2; return 1; }
