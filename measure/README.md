# 실측

실물 로봇에서 잰 값을 모으는 곳이다. 잰 값은 아래 표의 "반영 위치"에 넣고, 이 표에 값과 날짜를 남긴다.

- 원시 데이터(rosbag)는 `measure/bags/<yyyy-mm-dd>_<항목>/`에 둔다. git에 올리지 않는다(`.gitignore`).
- bringup은 실물 기본값이다. OpenCR은 노트북 USB에 바로 꽂고 12 V를 켠다(서보는 USB 전원으로 돌지 않는다).

```bash
ros2 launch turtlebot_bringup robot.launch.py
```

## 항목

| # | 항목 | 반영 위치 | 값 | 날짜 |
| --- | --- | --- | --- | --- |
| 1 | 카메라 intrinsic (fx, fy, cx, cy) | `sim/build_robot.py` | | |
| 3 | Gear friction (joint1–4 Coulomb, viscous) | `sim/build_robot.py` joint friction | | |
| 4 | 명령–반응 지연, image–joint stamp 차이 | 가상 OpenCR 지연, 카메라 publish 시각 | | |
| 5 | 서보 bus 주기 | 가상 OpenCR 주기 | | |
| 6 | Armature 검증 (step overshoot, 정착 시간) | `ARM_ARMATURE`, `WHEEL_ARMATURE` | | |
| 7 | 바퀴 반지름, track 폭 | `model/turtlebot.urdf`, `controllers.yaml` | | |
| 8 | 바닥 마찰, caster 저항 | `MATERIALS` | | |

## 방법

1. 카메라 intrinsic: K 행렬을 한 번 읽는다.

```bash
ros2 topic echo /camera/color/camera_info --once --field k
```

3. Gear friction: 관절 하나씩 같은 구간을 느린 일정 속도로 올렸다 내리며 `effort`(A)를 녹화한다. 같은 각도에서 두 방향 전류의 차이 절반이 마찰이다. 속도 두 개로 반복해 Coulomb과 viscous를 나눈다.

```bash
ros2 bag record -o measure/bags/$(date +%F)_friction /joint_states
```

4. 지연: 팔을 빠르게 움직이는 명령을 넣는 동안 녹화한다. 비교는 bag 수신 시각으로 한다.

```bash
ros2 bag record -o measure/bags/$(date +%F)_latency /joint_states /arm_controller/joint_trajectory /camera/color/image_raw
```

5. 서보 bus 주기: `ros2 topic hz /joint_states`는 controller 주기(50 Hz)일 뿐이다. 3·4번 bag에서 `position`·`effort` 값이 실제로 바뀌는 간격을 센다.
6. Armature 검증: 3번을 반영한 뒤, 4번 bag의 step 응답을 같은 명령의 가상 봇 응답과 겹쳐 본다.
7. 바퀴: 직진 1 m와 제자리 360° 회전에서 `/odom`과 줄자 값을 비교한다.
8. 바닥: 같은 `cmd_vel`에서 실물과 가상 봇의 이동 거리를 비교한다.

## 확인할 로그

`OpenCR feedback lost (N in a row, ...)` WARN 횟수를 센다. 실물 USB에서 read가 얼마나 자주 실패하는지 보여 준다.
