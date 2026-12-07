#!/bin/bash
# Open a tmux session with one pane per component of the real or the fake lab (doc/lab/real_lab_short_manual.md,
# doc/lab/fake_lab_short_manual.md). Each pane has run `crl_ros_source <domain>` (the fake lab: and its router setting)
# and has its start command typed in, not run:
# read or edit it, then press Enter. Ctrl-b d detaches and everything keeps running; running this again re-attaches.
#
# Usage: lab_tmux.sh real
#        lab_tmux.sh fake <scratch drive>    the fake lab's copy of the Drive (fake_lab_short_manual.md 1.4)
# Both can run at once: separate domains and routers, and the fake lab's monitor on port 8090, the real one's on 8080.

set -e
monitor="ros2 launch husky_assembly_teleop monitor.launch.py robots:=\"alice belle cindy\" \
plugins:=\"assembly_steps doc assembly_guide robot_control base_wiggle base_planner_panel arm_planner_panel obstacles\""

# * Each pane: its name, then the command typed into it; `|now` after it runs it at once (a robot's login: it starts
#   nothing on her, and her launch waits for her arms). The keepalives survive a short Wi-Fi drop.
ssh_opts="-o ConnectTimeout=5 -o ServerAliveInterval=10 -o ServerAliveCountMax=30"
case "$1" in
    real) session=real_lab setup="crl_ros_source 80" panes=(
              "monitor|$monitor process_directory:=data_design_study/261103_SRD"
              "relay|ros2 launch husky_assembly_teleop mocap.launch.py"
              "checks|ros2 node list"
              "alice|ssh $ssh_opts administrator@192.168.0.113|now"
              "belle|ssh $ssh_opts administrator@192.168.0.114|now"
              "cindy|ssh $ssh_opts administrator@192.168.0.115|now") ;;
    fake) [ -d "$2" ] || { echo "usage: $0 fake <scratch drive>: an existing folder" >&2; exit 2; }
          drive=$(printf %q "$(cd "$2" && pwd)")
          # ! The fake lab's own router on the loopback, connected to nothing; every pane's nodes connect only to it.
          session=fake_lab
          setup="crl_ros_source 70; export ZENOH_CONFIG_OVERRIDE='connect/endpoints=[\"tcp/127.0.0.1:7470\"];scouting/multicast/enabled=false'"
          panes=(
              "router|ZENOH_CONFIG_OVERRIDE='listen/endpoints=[\"tcp/127.0.0.1:7470\"];connect/endpoints=[];scouting/multicast/enabled=false' ros2 run rmw_zenoh_cpp rmw_zenohd"
              "monitor|$monitor process_directory:=data_design_study/261008_2ModulesDemo_purged_process drive_root:=$drive \
viser_port:=8090"
              "relay|ros2 launch husky_assembly_teleop mocap.launch.py sim:=true drive_root:=$drive"
              "robots|ros2 launch husky_assembly_teleop sim.launch.py robot:=all fake_motive:=true"
              "checks|ros2 node list") ;;
    *) echo "usage: $0 real | fake <scratch drive>" >&2; exit 2 ;;
esac

if ! tmux has-session -t "=$session" 2>/dev/null; then
    # ! A session left half built (Ctrl-C, an error) would be re-attached next time without its commands: remove it.
    trap 'tmux kill-session -t "=$session" 2>/dev/null' EXIT
    # * Built at this terminal's size: a resize on attach makes bash redraw the long typed commands in the wrong place.
    if [ -t 1 ]; then size=(-x "$(tput cols)" -y "$(tput lines)"); else size=(-x 220 -y 60); fi
    ids=()
    for i in "${!panes[@]}"; do
        if [ "$i" = 0 ]; then
            ids+=("$(tmux new-session -d -s "$session" "${size[@]}" -P -F '#{pane_id}')")
        else
            ids+=("$(tmux split-window -t "$session" -P -F '#{pane_id}')")
            tmux select-layout -t "$session" tiled
        fi
        tmux set-option -p -t "${ids[i]}" @name "${panes[i]%%|*}"
    done
    # * The name in each pane's top border: a pane option, since a shell or ssh overwrites the pane title.
    tmux set-option -t "$session" pane-border-status top
    tmux set-option -t "$session" pane-border-format " #{@name} "
    tmux set-option -t "$session" mouse on
    sleep 1  # the shells' prompts first
    # ! The command is typed only once the setup is done and the screen cleared (each pane signals its channel):
    #   keys typed while the setup runs are echoed where its output is, and then drawn again at the prompt.
    #   The channels are this run's own: tmux keeps a signal nobody waited for, which would end a later wait early.
    channel="${session}_$$_$(date +%s)"
    for i in "${!panes[@]}"; do
        tmux send-keys -t "${ids[i]}" "$setup; clear; tmux wait-for -S ${channel}_${i}" Enter
    done
    for i in "${!panes[@]}"; do
        timeout 60 tmux wait-for "${channel}_${i}" || echo "$0: pane ${panes[i]%%|*}: setup not done after 60 s" >&2
    done
    sleep 0.5  # the prompts after the clear
    for i in "${!panes[@]}"; do
        command="${panes[i]#*|}"
        tmux send-keys -t "${ids[i]}" "${command%|now}"
        [ "$command" = "${command%|now}" ] || tmux send-keys -t "${ids[i]}" Enter
    done
    tmux select-pane -t "${ids[0]}"
    trap - EXIT
fi
if [ -n "$TMUX" ]; then
    tmux switch-client -t "=$session"
else
    tmux attach -t "=$session"
fi
