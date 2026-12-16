from pathlib import Path

import mujoco
import mujoco.viewer


def main():
    scene = Path(__file__).resolve().parent / 'scene.xml'
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    if model.nkey < 1:
        raise RuntimeError('Key 0 is not defined in the model.')
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    mujoco.viewer.launch(model, data)


if __name__ == '__main__':
    main()
