# sim

Isaac Sim 쪽 실행, 씬, robot asset 빌드, 동작 점검. 모든 명령은 저장소 루트에서, ROS 2 Lyrical을 source한 셸에서 돌린다(가상 OpenCR과 센서 extension이 rclpy를 쓴다).

```bash
source /opt/ros/lyrical/setup.bash
```

## 가상 봇 띄우기

GUI, 기본 씬(`on_the_box`, 상자 위에서 바퀴가 떠 있음):

```bash
~/IsaacSim_venv/bin/python sim/run_virtual.py
```

바닥 씬, 창 없이:

```bash
~/IsaacSim_venv/bin/python sim/run_virtual.py scene --headless
```

| 인자 | 하는 일 |
| --- | --- |
| `[scene]` | `sim/` 안의 씬 이름(`on_the_box`, `scene`) 또는 `.usda` 경로 |
| `--headless` | 창 없이. 뷰포트를 그리지 않는다 |
| `--fast` | 실시간 상한을 끈다(데이터 수집) |
| `--command-delay 0.025` | 서보 명령을 늦춘다. 실물 bringup이 Pi에서 돌 때의 Wi-Fi·Pi 경로 |
| `--shadow` | 가상 OpenCR 없이 실물 상태를 따라간다(`twin/README.md`) |

로그에 `[vopencr] SIM READY`가 뜨면 bringup을 띄운다(`ros2_ws/README.md`). 10초마다 `real-time factor`가 찍힌다.

## 씬

| 파일 | 내용 |
| --- | --- |
| `scene.usda` | 교실 HDRI와 바닥, 로봇. 물리 200 Hz |
| `on_the_box.usda` | `scene.usda` + 몸체만 받치는 상자(0.30 × 0.20 × 0.10 m). 바퀴 시험, Parallel mode |
| `assets/` | 미로, 선반, 퍽, HDRI, 텍스처 |
| `waffle/waffle.usda` | robot asset (`build_robot.py`가 만든다). 직접 고치지 않는다. 이름 붙은 자세만 `waffle/payloads/poses.usda`에서 고친다 |

## robot asset 다시 만들기

`model/waffle.urdf`, 물리값(`build_robot.py` 상단 상수), 센서 설정을 바꾼 뒤:

```bash
~/IsaacSim_venv/bin/python sim/build_robot.py
```

## 동작 점검 (ROS 스택 없이 가상 OpenCR에 직접 붙음, 각 1–3분)

| 명령 | 확인하는 것 |
| --- | --- |
| `~/IsaacSim_venv/bin/python sim/checks/wheels.py` | 팔을 움직일 때 제자리 유지, 0.1 m/s 응답과 3초 주행 거리. `LIFT=1`: 바퀴 띄움 |
| `~/IsaacSim_venv/bin/python sim/checks/grasp.py` | 3 cm 큐브를 잡아 들고 5초 유지. `CUBE_FRICTION=0.3`처럼 마찰을 바꿀 수 있다 |
| `~/IsaacSim_venv/bin/python sim/checks/arm_hold.py` | stow와 수평 자세를 위·아래에서 접근해 유지할 때 관절 오차와 전류 |
| `~/IsaacSim_venv/bin/python sim/checks/board.py` | Stop → Play 뒤 목표 자세·바퀴 encoder 유지, torque off/on |
| `~/IsaacSim_venv/bin/python sim/checks/camera_board.py` | 두 카메라 앞에 체커보드를 놓고, 찾은 꼭짓점과 `camera_info` K로 투영한 위치의 차이 (2 px 안이면 OK, 2026-12-03 Pi 1.4 px, D435 0.7 px). ROS를 쓰니 `ROS_DOMAIN_ID`를 실물과 다르게 |

현재 기준값(2026-12-01): `wheels.py` 바닥에서 팔 움직일 때 2.5 mm, 0.1 m/s 3초 289 mm, 목표 속도의 0.997.

한 번에 하나만 돌린다. 둘 다 ROS domain과 `/tmp/vopencr`를 쓴다.
