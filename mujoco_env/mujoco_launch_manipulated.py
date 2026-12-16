import argparse
import json
import math
from pathlib import Path
import time

import mujoco
import mujoco.viewer
import zmq


# Provisional calibration: PP neutral command (rad) and direction for each axis.
# Each PP neutral value maps to the corresponding MJCF home control value.
PP_REFERENCE_RAD = {
    "FL": (0.11871797, 0.66404655, 1.69284150),
    "FR": (-0.11871797, 0.66404655, 1.69284150),
    "BL": (0.11871797, 0.78606965, 1.68216275),
    "BR": (-0.11871797, 0.78606965, 1.68216275),
}
AXIS_NAMES = ("Hip", "Leg", "Knee")
AXIS_DIRECTION = {
    "FL": {"Hip": +1, "Leg": +1, "Knee": +1},
    "FR": {"Hip": +1, "Leg": +1, "Knee": +1},
    "BL": {"Hip": +1, "Leg": +1, "Knee": +1},
    "BR": {"Hip": +1, "Leg": +1, "Knee": +1},
}
COMMAND_TIMEOUT = 0.5
DISPLAY_PERIOD = 1 / 60


def load_simulation():
    scene = Path(__file__).resolve().with_name("scene.xml")
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    home_id = model.key("home").id
    mujoco.mj_resetDataKeyframe(model, data, home_id)
    mujoco.mj_forward(model, data)
    calibration = {}
    for leg, references in PP_REFERENCE_RAD.items():
        for axis, reference in zip(AXIS_NAMES, references):
            name = f"{leg}_{axis}"
            actuator = model.actuator(name)
            calibration[name] = (
                actuator.id,
                reference,
                AXIS_DIRECTION[leg][axis],
                float(data.ctrl[actuator.id]),
                tuple(actuator.ctrlrange),
            )
    return model, data, calibration


def decode_targets(payload, calibration):
    try:
        frame = json.loads(payload)
        if frame["version"] != 1:
            return None
        positions = frame["positions_rad"]
        if set(positions) != calibration.keys():
            return None
        targets = {}
        for name, (actuator_id, reference, direction, home, limits) in calibration.items():
            angle = positions[name]
            if type(angle) not in (int, float) or not math.isfinite(angle):
                return None
            target = home + direction * (angle - reference)
            targets[actuator_id] = max(limits[0], min(limits[1], target))
        return targets
    except (ValueError, TypeError, KeyError, OverflowError):
        return None


def run_simulation(model, data, calibration, subscriber, viewer):
    last_command = None
    previous_tick = time.monotonic()
    next_display = previous_tick
    step_budget = 0.0
    timestep = model.opt.timestep
    print("Waiting for PrintPupper joint commands...", flush=True)

    while viewer.is_running():
        now = time.monotonic()
        was_active = last_command is not None
        if was_active and now - last_command >= COMMAND_TIMEOUT:
            last_command = None
            step_budget = 0.0
            print("Joint command timeout. Waiting for PrintPupper...", flush=True)

        if subscriber.poll(0):
            targets = decode_targets(subscriber.recv(), calibration)
            if targets is not None:
                for actuator_id, target in targets.items():
                    data.ctrl[actuator_id] = target
                if last_command is None:
                    print("Receiving joint commands.", flush=True)
                    previous_tick = now
                last_command = now

        if last_command is not None:
            # Bound catch-up after rendering or scheduling stalls.
            step_budget = min(step_budget + now - previous_tick, 0.02)
            steps = int(step_budget / timestep)
            if steps:
                mujoco.mj_step(model, data, nstep=steps)
                step_budget -= steps * timestep
        previous_tick = now

        if now >= next_display:
            viewer.sync()
            next_display = now + DISPLAY_PERIOD
        time.sleep(0.001)


def main():
    parser = argparse.ArgumentParser(description="Simulate live PrintPupper joint commands.")
    parser.add_argument(
        "--connect",
        default="tcp://127.0.0.1:5555",
        help="PrintPupper ZeroMQ publisher endpoint (default: %(default)s)",
    )
    args = parser.parse_args()
    model, data, calibration = load_simulation()

    try:
        with zmq.Context() as context, context.socket(zmq.SUB) as subscriber:
            subscriber.setsockopt(zmq.LINGER, 0)
            subscriber.setsockopt(zmq.CONFLATE, 1)
            subscriber.setsockopt(zmq.SUBSCRIBE, b"")
            subscriber.connect(args.connect)
            with mujoco.viewer.launch_passive(model, data) as viewer:
                run_simulation(model, data, calibration, subscriber, viewer)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
