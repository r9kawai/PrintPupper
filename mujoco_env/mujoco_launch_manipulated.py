import json
import math
import os
from pathlib import Path
from threading import Event
import time

import mujoco
import mujoco.viewer
import zmq


AXIS_NAMES = ("Hip", "Leg", "Knee")
AXIS_DIRECTION = {
    "FL": {"Hip": +1, "Leg": +1, "Knee": +1},
    "FR": {"Hip": +1, "Leg": +1, "Knee": +1},
    "BL": {"Hip": +1, "Leg": +1, "Knee": +1},
    "BR": {"Hip": +1, "Leg": +1, "Knee": +1},
}
COMMAND_TIMEOUT = 0.5
DISPLAY_PERIOD = 1 / 60
TELEMETRY_PERIOD = 1 / 5
TELEMETRY_LABELS = (
    "Mode\nCmd X (m/s)\nCmd Y (m/s)\nCmd yaw (rad/s)\n"
    "Cmd pitch (rad)\nCmd height (m)"
)


def load_simulation():
    scene = Path(__file__).resolve().with_name("scene.xml")
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    home_id = model.key("home").id
    mujoco.mj_resetDataKeyframe(model, data, home_id)
    mujoco.mj_forward(model, data)
    calibration = {}
    for leg, directions in AXIS_DIRECTION.items():
        for axis in AXIS_NAMES:
            name = f"{leg}_{axis}"
            actuator = model.actuator(name)
            calibration[name] = (
                actuator.id,
                directions[axis],
                tuple(actuator.ctrlrange),
            )
    return model, data, calibration


def decode_command(payload, calibration):
    try:
        frame = json.loads(payload)
        if frame["version"] != 1:
            return None
        positions = frame["positions_rad"]
        if set(positions) != calibration.keys():
            return None
        targets = {}
        for name, (actuator_id, direction, limits) in calibration.items():
            angle = positions[name]
            if type(angle) not in (int, float) or not math.isfinite(angle):
                return None
            target = direction * angle
            targets[actuator_id] = max(limits[0], min(limits[1], target))
        return targets, frame
    except (ValueError, TypeError, KeyError, OverflowError):
        return None


def format_telemetry_number(value):
    if type(value) in (int, float) and -1000 < value < 1000:
        text = f"{value:+08.3f}"
        if len(text) == 8:
            return text
    return "--------"


def format_telemetry(frame):
    mode = frame.get("mode")
    if not isinstance(mode, str) or mode not in ("DEACT", "REST", "TROT", "HANDS"):
        mode = "-----"

    velocity = frame.get("horizontal_velocity")
    if not isinstance(velocity, list) or len(velocity) != 2:
        velocity = [None, None]

    return "\n".join((
        f"{mode:<8}",
        format_telemetry_number(velocity[0]),
        format_telemetry_number(velocity[1]),
        format_telemetry_number(frame.get("yaw_rate")),
        format_telemetry_number(frame.get("pitch")),
        format_telemetry_number(frame.get("height")),
    ))


def run_simulation(model, data, calibration, subscriber, viewer, follow_body, show_telemetry):
    body_id = model.body("Body").id
    follow_height = float(data.xpos[body_id, 2])
    last_command = None
    telemetry = {}
    previous_tick = time.monotonic()
    next_display = previous_tick
    next_telemetry_check = previous_tick
    displayed_telemetry = None
    step_budget = 0.0
    timestep = model.opt.timestep
    print("Waiting for PrintPupper joint commands...", flush=True)

    while viewer.is_running():
        now = time.monotonic()
        was_active = last_command is not None
        if was_active and now - last_command >= COMMAND_TIMEOUT:
            last_command = None
            telemetry = {}
            step_budget = 0.0
            print("Joint command timeout. Waiting for PrintPupper...", flush=True)

        if subscriber.poll(0):
            decoded = decode_command(subscriber.recv(), calibration)
            if decoded is not None:
                targets, telemetry = decoded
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
            if follow_body.is_set():
                with viewer.lock():
                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                    viewer.cam.lookat[:2] = data.xpos[body_id, :2]
                    viewer.cam.lookat[2] = follow_height
            if now >= next_telemetry_check:
                text = format_telemetry(telemetry) if show_telemetry.is_set() else None
                if text != displayed_telemetry:
                    if text is None:
                        viewer.clear_texts()
                    else:
                        viewer.set_texts((
                            mujoco.mjtFontScale.mjFONTSCALE_100,
                            mujoco.mjtGridPos.mjGRID_TOPRIGHT,
                            TELEMETRY_LABELS,
                            text,
                        ))
                    displayed_telemetry = text
                next_telemetry_check = time.monotonic() + TELEMETRY_PERIOD
            viewer.sync()
            next_display = now + DISPLAY_PERIOD
        time.sleep(0.001)


def main():
    endpoint = os.environ.get("PRINTPUPPER_MUJOCO_BIND", "tcp://127.0.0.1:5555")
    model, data, calibration = load_simulation()
    follow_body = Event()
    follow_body.set()
    show_telemetry = Event()
    show_telemetry.set()

    def handle_key(keycode):
        if keycode == ord("F"):
            setting = follow_body
        elif keycode == ord("T"):
            setting = show_telemetry
        else:
            return
        if setting.is_set():
            setting.clear()
        else:
            setting.set()

    try:
        with zmq.Context() as context, context.socket(zmq.SUB) as subscriber:
            subscriber.setsockopt(zmq.LINGER, 0)
            subscriber.setsockopt(zmq.CONFLATE, 1)
            subscriber.setsockopt(zmq.SUBSCRIBE, b"")
            subscriber.connect(endpoint)
            with mujoco.viewer.launch_passive(model, data, key_callback=handle_key) as viewer:
                run_simulation(model, data, calibration, subscriber, viewer, follow_body, show_telemetry)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
