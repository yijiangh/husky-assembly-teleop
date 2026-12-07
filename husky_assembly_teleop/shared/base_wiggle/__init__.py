"""
The calibration wiggle: a short turn on the spot that measures the base's turning centre in the current arm pose.

  wiggle.py  its settings and schedule of commands, the poses the ideal robot turns through, and the estimate of
             the turning centre, creep and steering efficiency from a recorded run. Plain numpy, no ROS
  run.py     the wiggle on a robot, for any plugin's task: its sweep checked, its commands sent under a lease and a
             clearance, recorded, estimated and saved with base_exp's runs

Its panel is the `base_wiggle` plugin.
"""
