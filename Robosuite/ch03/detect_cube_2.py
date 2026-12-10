"""
버드뷰 이미지에서 OpenCV로 큐브의 픽셀 위치를 찾는다.
흑백 변환 (cvtColor) -> Canny -> findContours -> approxPolyDP -> 중심 표시
"""

import os
import sys
import time
import traceback

import cv2
import numpy as np
import robosuite as suite
import robosuite.macros as macros
from robosuite import load_composite_controller_config
from robosuite.utils.camera_utils import (
    get_camera_transform_matrix,
    get_real_depth_map,
    transform_from_pixels_to_world,
)

macros.IMAGE_CONVENTION = "opencv"

# 옵션
CAM_HEIGHT = 840
CAM_WIDTH = 840
INIT_Z = 1.5
BIRDVIEW_POS = [0, 0, 1.5]
AGENTVIEW_POS = [1.2, 0, 2.2]
CUBE_HALF = 0.02
STEP_MAX = 0.05
MAX_STEPS = 500
SHOW_MS = 2000
END_PAUSE = 2.0

# 환경 생성
config = load_composite_controller_config(robot="Panda")
env = suite.make(
    env_name="Lift",
    robots="Panda",
    has_renderer=False,
    has_offscreen_renderer=True,
    use_camera_obs=True,
    camera_depths=True,
    camera_names=["agentview", "birdview"],
    camera_heights=CAM_HEIGHT,
    camera_widths=CAM_WIDTH,
    horizon=3000,
)
env.reset()

EEF = env.sim.model.body_name2id("gripper0_right_eef")
CUBE = env.sim.model.body_name2id("cube_main")

def set_camera_pos(name, pos):
    cam_id = env.sim.model.camera_name2id(name)
    env.sim.model.cam_pos[cam_id] = pos
    env.sim.forward()

def show(name, rgb, wait=1):
    cv2.imshow(name, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    cv2.waitKey(wait)

def move_axis(axis, target, tol, grip, label, hold_xy=None):
    """axis 방향으로 target 까지 이동하며 agentview를 보여 준다.
    hold_xy=(x,y)를 주면 z로 내려가는 동안 x,y도 그 위치로 계속 맞춘다
    (긴 거리를 내려가면 그리퍼가 1cm 이상 밀려 집기에 실패하는 것을 막음)"""
    obs = None
    for n in range(MAX_STEPS):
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
        show("agentview", obs["agentview_image"])
    print(f"{label:<8}: {n} 스텝, 남은 거리 {abs(dist) * 100:.2f} cm")
    return obs

def hold(grip, steps):
    obs = None
    for _ in range(steps):
        obs, reward, done, info = env.step(np.array([0, 0, 0, 0, 0, 0, grip]))
        show("agentview", obs["agentview_image"])
    return obs

set_camera_pos("birdview", BIRDVIEW_POS)
set_camera_pos("agentview", AGENTVIEW_POS)

ok = False
try:
    # 로봇을 INIT_Z로 올림 (그리퍼 열림)
    obs = move_axis(2, INIT_Z, 0.05, -1, "초기 위치")

    # 큐브 픽셀 위치 검출
    color = obs["birdview_image"].copy()
    gray = cv2.cvtColor(color, cv2.COLOR_RGB2GRAY)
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
        raise SystemExit

    average_width = int(np.mean(approx[:, 0, 0]))
    average_height = int(np.mean(approx[:, 0, 1]))
    cv2.circle(color, (average_width, average_height), radius=5, color=(0, 0, 255), thickness=-1)
    # 파란 점 (큐브가 빨간색이라 빨간 점은 안 보임)
    print(f"큐브 픽셀 : (height, width) = ({average_height}, {average_width})")
    show("birdview", color, SHOW_MS)

    ok = True
    time.sleep(END_PAUSE)
except (KeyboardInterrupt, SystemExit):
    print("\n중단했습니다.")
except Exception:
    traceback.print_exc()
finally:
    cv2.destroyAllWindows()
    env.close()
    print("종료합니다.")
    sys.stdout.flush()
    os._exit(0 if ok else 1)