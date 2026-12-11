"""Drive the simulated robot with its own firmware code, using the same commands as the robot.

Type the robot's serial-monitor commands in the terminal (`w 40 0 0`, `g 30 1.5`, `t 0 10 0`,
`?` for the list); they go through the firmware's walking code ported to Python
(src/firmware/robot_firmware.py), so the robot moves as the real one would. The viewer keys change
the stride like the Linux client's keys.

Viewer keys:
  Up / Down          stride 10 mm more forward / back
  Page Up / Down     stride 10 mm more left / right
  Left / Right       turn 5 deg more left / right
  Enter              stop walking
  Delete             put the robot back at the origin, standing

Terminal, besides the robot's commands:
  push <fwd> <left>  kick the body (m/s)        follow   camera follows the robot on / off
  status             where the robot is         reset    back to the origin, standing
  help               this list                  quit

Examples:
  uv run python -m firmware.teleop
  uv run python -m firmware.teleop --friction 0.4   # a slippery floor
  uv run python -m firmware.teleop --stairs 0.005   # a staircase ahead with 5 mm steps
"""

import argparse
import queue
import signal
import threading
import time

import glfw
import mujoco
import mujoco.viewer

from src.firmware import robot_firmware as rf
from src.firmware.firmware_sim import FirmwareSim
from src.sim.mj_runtime import SpotMicroSim
from src.sim.stairs import Stairs

KEY_STRIDE_MM = 10.0  # the Linux client's stride keys (robot.cpp KEY_STRIDE_MM, KEY_TURN_DEG)
KEY_TURN_DEG = 5.0


class FirmwareTeleop:
    def __init__(self, sim: SpotMicroSim):
        self.robot = FirmwareSim(sim)
        self.follow = True
        self.running = True
        self.viewer = None
        # Keys and terminal lines arrive on other threads; the sim loop runs them between updates.
        self.actions = queue.Queue()

    # --- input ------------------------------------------------------------------------
    def on_key(self, key):
        def nudge(forward, left, turn):
            print(self.robot.robot.nudge_stride(forward, left, turn))

        bindings = {
            glfw.KEY_UP: lambda: nudge(KEY_STRIDE_MM, 0, 0),
            glfw.KEY_DOWN: lambda: nudge(-KEY_STRIDE_MM, 0, 0),
            glfw.KEY_PAGE_UP: lambda: nudge(0, KEY_STRIDE_MM, 0),
            glfw.KEY_PAGE_DOWN: lambda: nudge(0, -KEY_STRIDE_MM, 0),
            glfw.KEY_LEFT: lambda: nudge(0, 0, KEY_TURN_DEG),
            glfw.KEY_RIGHT: lambda: nudge(0, 0, -KEY_TURN_DEG),
            glfw.KEY_ENTER: lambda: print(self.robot.command("w")),
            glfw.KEY_DELETE: self.robot.reset,
        }
        if key in bindings:
            self.actions.put(bindings[key])

    def parse(self, line):
        """One terminal line -> an action for the sim loop (or None)."""
        parts = line.split()
        if not parts:
            return None
        name = parts[0].lower()
        if name == "help":
            print(__doc__.split("Examples:")[0])
            return None
        if name in ("quit", "exit"):
            self.running = False
            return None
        if name == "push":
            forward, left = (float(a) for a in (parts[1:] + ["0", "0"])[:2])
            return lambda: self.push(forward, left)
        if name == "follow":
            return lambda: self.set_follow(not self.follow)
        if name == "status":
            return self.print_status
        if name == "reset":
            return self.robot.reset
        return lambda: print(self.robot.command(line))

    def read_terminal(self):
        print("robot commands as on the serial monitor ('?' for them, 'help' for the simulator's)")
        while self.running:
            try:
                line = input("> ")
            except EOFError:  # no terminal attached: keep going with the viewer keys only
                print("\n(no terminal input; use the viewer keys, close the window to quit)")
                break
            try:
                action = self.parse(line)
            except ValueError:
                print("arguments must be numbers")
                continue
            if action is not None:
                self.actions.put(action)

    # --- simulator-only commands --------------------------------------------------------
    def push(self, forward, left):
        a = self.robot.sim.model.jnt_dofadr[
            mujoco.mj_name2id(self.robot.sim.model, mujoco.mjtObj.mjOBJ_JOINT, "root")]
        # world frame: the robot's forward is -Y, its left +X
        self.robot.sim.data.qvel[a] += left
        self.robot.sim.data.qvel[a + 1] -= forward

    def set_follow(self, on):
        self.follow = on
        camera = self.viewer.cam
        if on:
            camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            camera.trackbodyid = self.robot.sim.base_id
            camera.distance = 1.0
            camera.elevation = -25
        else:
            camera.type = mujoco.mjtCamera.mjCAMERA_FREE

    def print_status(self):
        forward, left, height = self.robot.position()
        roll, pitch, yaw = self.robot.tilt()
        print(f"moved {forward:.0f} fwd {left:.0f} left mm, height {height:.0f} mm | "
              f"roll {roll:.1f} pitch {pitch:.1f} yaw {yaw:.1f} deg")

    # --- loop -------------------------------------------------------------------------
    def overlay(self):
        firmware = self.robot.robot
        s, p = firmware.stride_target, firmware.move_target
        forward, left, height = self.robot.position()
        roll, pitch, yaw = self.robot.tilt()
        labels = "stride\ngait\nbody\nmoved\ntilt"
        values = (f"{s.forward:.0f} fwd {s.left:.0f} left mm, turn {s.turn:.0f} deg\n"
                  f"steps {firmware.step_height:.0f} mm high, {firmware.step_rate:.1f} per s\n"
                  f"height {p.height:.0f} mm, shift {p.forward:.0f} {p.left:.0f} mm\n"
                  f"{forward:.0f} fwd {left:.0f} left mm, height {height:.0f} mm\n"
                  f"roll {roll:.1f} pitch {pitch:.1f} yaw {yaw:.0f} deg"
                  + ("\nFELL (Delete to reset)" if self.robot.fallen() else ""))
        self.viewer.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, labels, values))

    def overlay_loop(self):
        # set_texts() blocks until the next rendered frame, so keep it off the sim thread.
        while self.running and self.viewer.is_running():
            self.overlay()
            time.sleep(0.1)

    def step(self):
        while not self.actions.empty():
            try:
                self.actions.get_nowait()()
            except Exception as error:  # a bad command shouldn't stop the simulator
                print(f"error: {error}")
        message = self.robot.step()
        if message:
            print(message)

    def sim_loop(self, handle_return):
        viewer = self.viewer = handle_return.get()
        try:
            self.set_follow(True)
            threading.Thread(target=self.read_terminal, daemon=True).start()
            threading.Thread(target=self.overlay_loop, daemon=True).start()
            deadline = time.perf_counter()
            while self.running and viewer.is_running():
                with viewer.lock():
                    self.step()
                viewer.sync()
                # Real time: one firmware update every 20 ms; give up catching up after 0.1 s.
                deadline += rf.UPDATE_S
                now = time.perf_counter()
                if deadline > now:
                    time.sleep(deadline - now)
                elif now - deadline > 0.1:
                    deadline = now
        finally:
            self.running = False
            viewer.close()

    def run(self):
        # The GUI runs on the main thread (Wayland's window decorations fail on another one), the
        # simulator on a worker, as in reference_gait/teleop.py.
        handle_return = queue.Queue(1)
        threading.Thread(target=self.sim_loop, args=(handle_return,), daemon=True).start()
        mujoco.viewer._launch_internal(self.robot.sim.model, self.robot.sim.data, run_physics_thread=False,
                                       handle_return=handle_return, key_callback=self.on_key,
                                       show_left_ui=False, show_right_ui=False)
        self.running = False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--friction", type=float, help="floor friction (default 1; wood ~0.5, tiles ~0.4)")
    ap.add_argument("--stairs", type=float, default=0.0, help="a staircase ahead with this step height (m)")
    args = ap.parse_args()
    sim = SpotMicroSim(stairs=Stairs(rise=args.stairs) if args.stairs > 0 else None)
    if args.friction is not None:
        sim.set_floor_friction(args.friction)
    # Wayland can't report window positions; GLFW warns about it on every launch.
    glfw.ERROR_REPORTING = {glfw.FEATURE_UNAVAILABLE: "ignore", None: "warn"}
    # The main thread sits in the GUI's C++ loop, so let Ctrl+C kill the process directly.
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    FirmwareTeleop(sim).run()


if __name__ == "__main__":
    main()
