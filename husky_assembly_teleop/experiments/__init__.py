"""
Offline analysis of recorded experiments, run from `scripts/`; the monitor never imports it.

It may import any package below it, plugins included; nothing imports it except scripts and tests.

  base_exp/      the base experiment's reports over all runs, and the robot model fitted to them
  base_planner/  the base planner experiment's report, one run's report and one attempt's picture
  as_built/      one lab day's as-built records as the 3D assembly page (`scripts/as_built_page.py`)
  assembly_plan_check.py  every arm movement of a process's first actions planned headless, at the authored or
                          perturbed bases (`python -m husky_assembly_teleop.experiments.assembly_plan_check PROCESS`)
  guide_check.py          a process walked in the guide's order, every park, drive and arm motion planned headless
                          (`python -m husky_assembly_teleop.experiments.guide_check PROCESS`); its planner calls are
                          in guide_check_plans.py
"""
