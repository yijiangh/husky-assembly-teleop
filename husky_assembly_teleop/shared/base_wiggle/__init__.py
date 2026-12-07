"""
The calibration wiggle: a short turn on the spot that measures the base's turning centre in the current arm pose.

  wiggle.py  its settings and schedule of commands, the poses the ideal robot turns through, and the estimate of
             the turning centre, left offset and steering efficiency from a recorded run. Plain numpy, no ROS
  run.py     the wiggle on a robot, for any plugin's task: its sweep checked, its commands sent under a lease and a
             clearance and a heading limit, recorded, estimated and saved in its own recordings folder
  store.py   every wiggle that ended done, per robot, and whether the newest still holds for the arms now

Its panel is the `base_wiggle` plugin, which offers the store as `BaseWiggleContract`.
"""
