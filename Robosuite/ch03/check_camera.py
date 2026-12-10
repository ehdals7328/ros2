import os
import sys
import time
import traceback

import cv2
import numpy as np
import robosuite as suite
import robosuite.macros as macros
from robosuite import load_composite_controller_config

macros.IMAGE_CONVENTION = "opencv"

# 옵션
CAMERA_NAMES = ["agentview", "birdview"] # frontview, sideview 도 있음
CAM_HEIGHT = 840 #840
CAM_WIDTH = 840  #840
N_STEPS = 300
END_PAUSE = 2.0

config = load_composite_controller_config(robot="Panda")
env = suite.make(
    env_name="Lift",
    robots="Panda",
    controller_configs=config,
    has_renderer=False,
    has_offscreen_renderer=True,
    use_camera_obs=True,
    camera_depths=True,
    camera_names=CAMERA_NAMES,
    camera_heights=CAM_HEIGHT,
    camera_widths=CAM_WIDTH,
)
obs = env.reset()
print({k: v.shape for k, v in obs.items() if k.endswith("_image") or k.endswith("_depth")})


def show(name, rgb):
    """robosuite의 RGB 이미지를 OpenCV 창에 표시"""
    cv2.imshow(name, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))

ok = False
try:
    for i in range(N_STEPS):
        action = np.random.randn(env.action_dim)
        obs, reward, done, info = env.step(action)
        for cam in CAMERA_NAMES:
            show(cam, obs[f"{cam}_image"])
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
        if done:
            break
    ok = True
    time.sleep(END_PAUSE)
except KeyboardInterrupt:
    print("\n사용자가 중단했습니다.")
except Exception:
    traceback.print_exc()
finally:
    cv2.destroyAllWindows()
    env.close()
    print("종료합니다.")
    sys.stdout.flush()
    os._exit(0 if ok else 1)