import os

class ConfigEx:
    if os.environ.get("PRINTPUPPER_MUJOCO_RUN") == "1":
        MUJOCO_RUN = 1
    else:
        MUJOCO_RUN = 0

    if os.environ.get("PRINTPUPPER_SERVO_DISABLE") == "1":
        SERVO_DISABLE = 1
    else:
        SERVO_DISABLE = 0

    print(f"{MUJOCO_RUN=}")
    print(f"{SERVO_DISABLE=}")

