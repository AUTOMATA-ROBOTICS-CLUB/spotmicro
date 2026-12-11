"""Record the simulator walks shown on the Field Manual's simulator section (docs/src/simrec.json).

Two step cycles of `w 60 0 0` with 20 mm steps, at 1 and at 2 steps per second, sampled every
20 ms after the stride has eased in: the step phase, each foot's load and the sideways force it
needs (as a share of its load), how fast each foot moves over the floor, the front-left femur's
target, angle and torque, and the body's tilt, height and distance. Plus the feet's loads standing.

    cd simulation && uv run python ../docs/record_walks.py && python ../docs/build.py
"""

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

DOCS = Path(__file__).resolve().parent
sys.path.insert(0, str(DOCS.parent / "simulation"))
from firmware.firmware_sim import FirmwareSim
from sim.mj_runtime import LEG_NAMES

OUT = DOCS / "src" / "simrec.json"
FIRMWARE_LEGS = ("fl", "fr", "rl", "rr")
CYCLES = 2


class Recorder:
    def __init__(self):
        self.fs = FirmwareSim()
        self.model, self.data = self.fs.sim.model, self.fs.sim.data
        # MuJoCo's leg order is fr, fl, rr, rl; the page uses the firmware's FL, FR, RL, RR.
        self.order = [LEG_NAMES.index(name) for name in FIRMWARE_LEGS]
        self.femur_fl = LEG_NAMES.index("fl") * 3 + 1

    def foot_contacts(self):
        """Each foot's load and the sideways force on it (N), in firmware leg order."""
        load, sideways = np.zeros(4), np.zeros(4)
        for c in range(self.data.ncon):
            contact = self.data.contact[c]
            for k, geom in enumerate(self.fs.sim.foot_geom_ids):
                if geom in (contact.geom1, contact.geom2):
                    force = np.zeros(6)  # normal, then the two friction directions
                    mujoco.mj_contactForce(self.model, self.data, c, force)
                    load[k] += force[0]
                    sideways[k] += math.hypot(force[1], force[2])
        return load[self.order], sideways[self.order]

    def foot_speeds(self):
        """How fast each foot moves over the floor (mm/s), in firmware leg order."""
        speeds = []
        for k in self.order:
            velocity = np.zeros(6)  # turning, then moving; in the world frame
            mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_SITE,
                                     self.fs.sim.foot_site_ids[k], velocity, 0)
            speeds.append(round(math.hypot(velocity[3], velocity[4]) * 1000))
        return speeds

    def walk(self, step_rate):
        fs = self.fs
        fs.reset()
        fs.command(f"g 20 {step_rate:g}")
        fs.command("w 60 0 0")
        fs.run(3.0)  # the stride eases in at 40 mm/s
        start = fs.position()[0]
        actuator, joint = fs.sim.act_ids[self.femur_fl], fs.sim.qpos_adr[self.femur_fl]
        rows = []
        for _ in range(round(CYCLES / step_rate / 0.02)):
            fs.step()
            roll, pitch, _ = fs.tilt()
            forward, _, height = fs.position()
            load, sideways = self.foot_contacts()
            rows.append({
                "ph": round(fs.robot.phase, 3),
                "f": [round(x, 2) for x in load],
                "mu": [round(sideways[i] / load[i], 3) if load[i] > 0.5 else None for i in range(4)],
                "v": self.foot_speeds(),
                "tg": round(math.degrees(self.data.ctrl[actuator]), 2),
                "q": round(math.degrees(self.data.qpos[joint]), 2),
                "tq": round(float(self.data.actuator_force[actuator]), 3),
                "p": round(pitch, 2), "r": round(roll, 2), "h": round(height, 1),
                "x": round(forward - start, 1), "full": fs.servos_at_full_torque(),
            })
        return {"rate": step_rate, "rows": rows}

    def standing_loads(self):
        self.fs.reset()
        self.fs.run(1.0)
        return [round(x, 2) for x in self.foot_contacts()[0]]


def main():
    recorder = Recorder()
    recordings = {"1": recorder.walk(1.0), "2": recorder.walk(2.0), "standing": recorder.standing_loads()}
    OUT.write_text(json.dumps(recordings, separators=(",", ":")))
    for key in ("1", "2"):
        rows = recordings[key]["rows"]
        print(f"{key} step/s: {rows[-1]['x'] / CYCLES:.1f} mm per cycle")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
