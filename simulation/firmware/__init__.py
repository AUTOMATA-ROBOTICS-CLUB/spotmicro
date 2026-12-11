"""Our robot's own firmware walking code in the simulator.

  robot_firmware.py   robot.cpp's walking code in Python
  firmware_sim.py     runs it on the MuJoCo model, every 20 ms as on the robot

Scripts (run from simulation/):
  uv run python -m firmware.teleop        viewer, robot commands in the terminal
  uv run python -m firmware.gait_check    measure strides and gaits
"""
