import os
import sys
import time
import traceback

import numpy as np
import robosuite as suite
from robosuite import load_composite_controller_config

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

N_STEPS = 1000
END_PAUSE = 2.0

ok = False
try:
    for i in range(N_STEPS):
        action = np.random.randn(env.action_dim)
        # action = np.zeros(env.action_dim)
        obs, reward, done, info = env.step(action)
        env.render()
        if done:
            break
    print(f"{i + 1} 스텝 실행 완료")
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