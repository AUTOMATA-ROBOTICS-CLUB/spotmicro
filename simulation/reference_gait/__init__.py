"""Scripts for Leika's gait (speeds in m/s, src/reference_gait/firmware_gait.py):
  uv run python -m reference_gait.teleop         viewer, drive with the keys
  uv run python -m reference_gait.replay_gait    walk one direction and check it
  uv run python -m reference_gait.optimize_gait  fit the speed -> stride map (gait_coef.json)
  uv run python -m reference_gait.demo           the stand / walk / rest interface
"""
