import sys
import time
import traceback
import os

import numpy as np
import robosuite as suite
from robosuite import load_composite_controller_config

N_STEPS = 1000  # 실행할 스텝 수
END_PAUSE = 2.0 # 끝 난 뒤 화면 유지 [초]

# Panda 기본 컨트롤러 (BASIC, 팔 OSC_POSE)
config = load_composite_controller_config(robot="Panda")

env = suite.make(
    env_name="Lift",
    robots="Panda",
    controller_configs=config,
    has_renderer=True,
    has_offscreen_renderer=False,
    use_camera_obs=False,
)
env.reset()

robot = env.robots[0]  # 시뮬레이션 안의 첫 번째(현재 활성)로봇

ok = False
try:
    for i in range(N_STEPS):
        action = np.random.randn(env.action_dim)
        obs, reward, done, info = env.step(action)

        joint_angle = robot._joint_positions
        # joint_angle = obs["robot0_joint_pos"]
        print(f"joint angle : {np.round(joint_angle, 4)}")

        env.render()
        if done:
            break
    ok = True
    time.sleep(END_PAUSE)
except KeyboardInterrupt:
    print("\n사용자가 중단했습니다.")
except Exception:
    traceback.print_exc()
finally:
    env.close()
    print("종료합니다.")
    sys.stdout.flush()
    os._exit(0 if ok else 1)