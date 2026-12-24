import json
import os

import zmq


LEG_NAMES = ("FL", "FR", "BL", "BR")
AXIS_NAMES = ("Hip", "Leg", "Knee")


def format_positions(positions):
    return ", ".join(
        f"{leg} " + " ".join(
            f"{axis}={positions[f'{leg}_{axis}']:5.2f}" for axis in AXIS_NAMES
        )
        for leg in LEG_NAMES
    )


def main():
    endpoint = os.environ.get("PRINTPUPPER_MUJOCO_BIND", "tcp://127.0.0.1:5555")

    with zmq.Context() as context, context.socket(zmq.SUB) as subscriber:
        subscriber.setsockopt(zmq.LINGER, 0)
        subscriber.setsockopt(zmq.SUBSCRIBE, b"")
        subscriber.connect(endpoint)
        try:
            while True:
                # A finite poll lets Python handle Ctrl+C even when no frames arrive.
                if subscriber.poll(250):
                    frame = json.loads(subscriber.recv())
                    print(format_positions(frame["positions_rad"]), flush=True)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
