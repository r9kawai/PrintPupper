import json
import os

import zmq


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
                    print(json.dumps(frame, separators=(",", ":")), flush=True)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
