"""Leika's gait (speeds in m/s): the simulator's original gait.

  firmware_gait.py    SpotMicroESP32-Leika's walk_state.h and legIK in Python, with the measured
                      leg sizes the model is built from
  robot.py            a simple stand / walk / rest interface (constants.py: its enums)

Scripts (run from simulation/):
  uv run python -m reference_gait.teleop         viewer, drive with the keys
  uv run python -m reference_gait.replay_gait    walk one direction and check it
  uv run python -m reference_gait.optimize_gait  fit the speed -> stride map (model/gait_coef.json)
  uv run python -m reference_gait.demo           the stand / walk / rest interface
"""
