"""
1. Birdview로 큐브를 찾아 월드 좌표 계산
2. 큐브 위로 가서 내려가 잡기
3. 들어올려 목표위치(TARGET) 위로 옮기기
4. 내려가다 힘 센서로 테이블에 닿으면 멈추고 놓기
5. 놓인 위치와 목표의 차이 확인

사용하는 센서 / RGB - Depth / FORCE / ENCODER / 
"""
import os
import sys
import traceback
import time

import cv2
import numpy as np
import robosuite as suite
import robosuite.macros as macros
from robosuite import load_composite_controller_config
from robosuite.utils.placement_samplers import UniformRandomSampler
from robosuite.utils.camera_utils import (
    get_camera_transform_matrix,
    get_real_depth_map,
    transform_from_pixels_to_world,
)

macros.IMAGE_CONVENTION = "opencv"
config = load_composite_controller_config(robot="Panda")

# place pos
TARGET = np.array([0.05, 0.15])

# 힘 센서 옵션
FORCE_CHECK = True    # True: 닿으면 멈추고 물러남 / False: 계속 누름
FORCE_LIMIT = 10.0    # [N] 이 값보다 Fz가 크면 '닿았다' 고 판단
BACK_OFF = 0

# 카메라 센서 옵션
CAM_HEIGHT = 840  # 840 x 840 설정
CAM_WIDTH = 840
INIT_Z = 1.6
CUBE_HALF = 0.02
STEP_MAX = 0.05
MAX_STEPS = 500
SHOW_MS = 2000
CAMERA_NAMES = ["agentview", "birdview"]
BIRDVIEW_POS = [0, 0, 1.765] # 0 0 1.7
AGENTVIEW_POS = [1.2, 0, 2.2]

placement_initializer = UniformRandomSampler(
    name="pos",
    mujoco_objects=None,
    x_range=[-0.12, 0.12], # 초기 0.15
    y_range=[-0.12, 0.12],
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
    has_renderer=False,
    has_offscreen_renderer=True,
    use_camera_obs=True,
    camera_depths=True,
    camera_names=CAMERA_NAMES,
    camera_heights=CAM_HEIGHT,
    camera_widths=CAM_WIDTH,
    horizon=3000,
    placement_initializer=placement_initializer,
)
obs = env.reset()
robot = env.robots[0]

EEF = env.sim.model.body_name2id("gripper0_right_eef")
CUBE = env.sim.model.body_name2id("cube_main")
robot_pos = env.sim.data.body_xpos[EEF].copy()
robot_pos_init = robot_pos.copy()
# cube_pos = env.sim.data.body_xpos[CUBE].copy() # 사용하지 않음 (정답용)

def ee_force_z():
    """엔드 이펙터 힘 센서의 z 성분 [N]"""
    return env.robots[0].ee_force["right"][2]

def show_all(obs, wait=1):
    """CAMERA_NAMES에 등록된 모든 카메라 화면을 한 번에 갱신"""
    for cam in CAMERA_NAMES:
        cv2.imshow(cam, cv2.cvtColor(obs[f"{cam}_image"], cv2.COLOR_RGB2BGR))
    if cv2.waitKey(wait) & 0xFF == ord("q"):
        raise KeyboardInterrupt

def detect_cube(obs): 
    color = obs["birdview_image"].copy() # RGB
    gray = cv2.cvtColor(color, cv2.COLOR_RGB2GRAY) # Grayscale
    edges = cv2.Canny(gray, threshold1=200, threshold2=200)
    contours, _ = cv2.findContours(edges.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    approx = None
    for contour in contours:
        if len(contour) >= 4:
            poly = cv2.approxPolyDP(contour, 0.04 * cv2.arcLength(contour, True), True)
            if len(poly) == 4:
                approx = poly
                cv2.drawContours(color, [approx], 0, (0, 255, 0), 2)

    if approx is None:
        print("큐브(꼭짓점 4개 윤곽)를 찾지 못했습니다.")
        return None
    
    average_width = int(np.mean(approx[:, 0, 0]))
    average_height = int(np.mean(approx[:, 0, 1]))
    cv2.circle(color, (average_width, average_height), radius=5, color=(0, 0, 255), thickness=-1)
    # 파란 점 (큐브가 빨간색이라 빨간 점은 안 보임)
    print(f"큐브 픽셀 : (height, width) = ({average_height}, {average_width})")
    cv2.imshow("birdview", cv2.cvtColor(color, cv2.COLOR_RGB2BGR))

    depth_img = get_real_depth_map(env.sim, obs["birdview_depth"]) # 실제 거리
    world_to_cam_matrix = get_camera_transform_matrix(
        sim=env.sim, camera_name="birdview", camera_height=CAM_HEIGHT, camera_width=CAM_WIDTH
    )
    cam_to_world_matrix = np.linalg.inv(world_to_cam_matrix)
    cube_world = transform_from_pixels_to_world(
        pixels=np.array([average_height, average_width]),
        depth_map=depth_img,
        camera_to_world_transform=cam_to_world_matrix,
    )
    return cube_world

def move_axis(axis, target, tol, grip, label, hold_xy=None, force_limit=None):
    """target 까지 이동하며 2개의 view를 보여줌, force_limit 초과 시 그 자리에서 즉시 정지"""
    obs = None
    dist = 0.0
    for n in range(MAX_STEPS):
        if FORCE_CHECK and force_limit is not None and ee_force_z() > force_limit:
            print(f"[{label}] 충돌 감지! (Fz={ee_force_z():.1f}N)")
            return obs

        pos = env.sim.data.body_xpos[EEF]
        dist = target - pos[axis]
        if abs(dist) <= tol:
            break

        action = np.zeros(7)
        action[axis] = np.clip(dist / STEP_MAX, -1, 1)
        if hold_xy is not None:
            action[0] = np.clip((hold_xy[0] - pos[0]) / STEP_MAX, -1, 1)
            action[1] = np.clip((hold_xy[1] - pos[1]) / STEP_MAX, -1, 1)
        action[6] = grip
        obs, reward, done, info = env.step(action)
        show_all(obs)

    print(f"{label:<8}: {n} 스텝, 남은 거리 {abs(dist) * 100:.2f} cm")
    return obs

def hold(grip, steps):
    obs = None
    for _ in range(steps):
        obs, reward, done, info = env.step(np.array([0, 0, 0, 0, 0, 0, grip]))
        show_all(obs)
    return obs


ok = False
try:

    for trial in range(5): # 5
        print(f"=========={trial + 1}번째 시도==========")
        obs = env.reset()

        bird_id = env.sim.model.camera_name2id("birdview")
        agent_id = env.sim.model.camera_name2id("agentview")
        env.sim.model.cam_pos[bird_id] = BIRDVIEW_POS
        env.sim.model.cam_pos[agent_id] = AGENTVIEW_POS
        env.sim.forward()

        obs = move_axis(2, INIT_Z, 0.05, -1, "초기 위치") # birdview 에서 그리퍼 안보일 때 까지


        cube = detect_cube(obs) # 큐브 픽셀 -> 좌표 및 외곽선 시각화
        if cube is None:
            continue

        cv2.waitKey(SHOW_MS)
        real_pos = env.sim.data.body_xpos[CUBE]

        print(f"cube_pos (카메라) : {np.round(cube, 4)}")
        print(f"real_pos (실제)   : {np.round(real_pos, 4)}")
        print(f"차이 [cm]         : {np.round((cube - real_pos) * 100, 2)}")

        move_axis(0, cube[0], 0.001, -1, "x 이동") # 1차 테스트 후 수정
        move_axis(1, cube[1], 0.003, -1, "y 이동")
        move_axis(2, cube[2] - CUBE_HALF, 0.005, -1, "z 이동", hold_xy=cube[:2])
        hold(1, 25)

        move_axis(2, robot_pos_init[2], 0.01, 1, "들기")
        hold(1, 25)
        if not env._check_success():
            print("들기 실패! 큐브가 바닥에 있습니다.")
            continue

        print(f"현재 큐브 높이 : {env.sim.data.body_xpos[CUBE][2]:.4f}m, 성공: {env._check_success()}")
        time.sleep(2.0)

        move_axis(0, TARGET[0], 0.001, 1, "TARGET:X 이동")
        move_axis(1, TARGET[1], 0.003, 1, "TARGET:Y 이동")
        move_axis(2, 0.79, 0.005, 1, "TARGET:Z 이동", hold_xy=TARGET,force_limit=FORCE_LIMIT)

        hold(-1, 25)

        move_axis(2, 1, 0.02, -1, "복귀:Z 상승")

        placed_xy = env.sim.data.body_xpos[CUBE][:2]
        diff_xy = (placed_xy - TARGET) * 100          # [Δx, Δy] cm 단위
        dist_err = np.linalg.norm(placed_xy - TARGET) * 100  # 직선 거리 오차 cm 단위

        print(f"놓인 위치 : {np.round(placed_xy, 4)} | 목표 : {TARGET}")
        print(f"축별 오차 : {np.round(diff_xy, 2)} cm | 직선 오차 : {dist_err:.2f} cm")

    ok = True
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