""" lift 코드를 활용해 Pick and Place 구현 """
import os
import sys
import time
import traceback

import numpy as np
import robosuite as suite
from robosuite import load_composite_controller_config
from robosuite.utils.placement_samplers import UniformRandomSampler

config = load_composite_controller_config(robot="Panda")

placement_initializer = UniformRandomSampler(
    name="pos",
    mujoco_objects=None,
    x_range=[-0.2, 0.2],
    y_range=[-0.2, 0.2],
    rotation=None,
    ensure_object_boundary_in_range=False,
    ensure_valid_placement=True,
    reference_pos=[0, 0, 0.8],
    z_offset=0.01,
)

env = suite.make(
    env_name="Lift",
    robots="Panda",
    controller_configs=config,
    has_renderer=True,
    has_offscreen_renderer=False,
    use_camera_obs=False,
    placement_initializer=placement_initializer,
)

env.reset()

EEF = env.sim.model.body_name2id("gripper0_right_eef")
CUBE = env.sim.model.body_name2id("cube_main")

robot_pos = env.sim.data.body_xpos[EEF].copy()
robot_pos_init = robot_pos.copy() # 초기위치
cube_pos = env.sim.data.body_xpos[CUBE].copy()
dst_pos = np.array([0.2, 0.2, 0])

print(f"robot_pos : {robot_pos}")
print(f"cube_pos : {cube_pos}")

#move_x = cube_pos[0] - robot_pos[0]
#move_y = cube_pos[1] - robot_pos[1]
#move_z = cube_pos[2] - robot_pos[2]
#print(move_x, move_y, move_z) # 거리 차이

action_open = np.array([0, 0, 0, 0, 0, 0, -1])
action_close = np.array([0, 0, 0, 0, 0, 0, 1])

STEP_MAX = 0.25 # OSC_POSE output_max : 행동 1.0 = 5cm


def move_axis(axis, target, tol, grip): # 한 축씩 이동함
    n = 0
    while True:
        pos = env.sim.data.body_xpos[EEF] # 현재 end-effecter 위치
        err = target - pos[axis] # 거리계산
        if abs(err) <= tol or n >= 500: # 허용오차 또는 최대시행횟수
            return n
        action = np.zeros(7)
        action[axis] = np.clip(err / STEP_MAX, -1, 1) # -1 ~ 1
        action[6] = grip # 7열은 그리퍼
        env.step(action) # x, y, z , r, p, y, g
        env.render()
        n += 1


ok = False
try:

    move_axis(0, cube_pos[0], 0.001, -1)
    move_axis(1, cube_pos[1], 0.001, -1)
    move_axis(2, cube_pos[2], 0.01, -1)

    for _ in range(20):
        env.step(action_close)
        env.render()

    move_axis(2, robot_pos_init[2], 0.01, 1)
    print("lift:", env._check_success())

    move_axis(0, dst_pos[0], 0.01, 1)
    move_axis(1, dst_pos[1], 0.01, 1)
    move_axis(2, cube_pos[2] + 0.005, 0.01, 1)

    for _ in range(20):
        env.step(action_open)
        env.render()

    move_axis(2, robot_pos_init[2], 0.01, -1)
    move_axis(0, robot_pos_init[0], 0.01, -1)
    move_axis(1, robot_pos_init[1], 0.01, -1)

    print("성공:", env._check_success())

except KeyboardInterrupt:
    print("\n사용자가 중단했습니다.")

except Exception:
    traceback.print_exc()
finally:
    env.close()
    print("종료합니다.")
    sys.stdout.flush()
    os._exit(0 if ok else 1)