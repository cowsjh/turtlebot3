# waffle-rmx52 — 가상 봇과 디지털 트윈

waffle-rmx52는 TurtleBot3 Waffle Pi 차체에 OpenMANIPULATOR-X(RMX52) 팔, LDS-03 LiDAR, RealSense D435를 단 로봇이다. 이 저장소는 그 로봇의 Isaac Sim 가상 봇, 실물과 같은 ROS 2 스택, 실물과 가상 봇을 잇는 Shadow·Parallel mode, 실측 기록을 담는다.

| 폴더 | 내용 |
| --- | --- |
| [`model/`](model/README.md) | URDF·SRDF와 메시. Isaac asset과 ROS가 같이 쓴다 |
| [`sim/`](sim/README.md) | Isaac 실행(`run_virtual.py`), 씬(`scene.usda` 바닥, `on_the_box.usda` 상자 위), asset 빌드(`build_robot.py`), 동작 점검(`checks/`) |
| [`exts/`](exts/README.md) | Isaac extension: `waffle.vopencr`(가상 OpenCR), `waffle.sensors`(LiDAR·D435), `waffle.shadow`(Shadow mode) |
| [`ros2_ws/`](ros2_ws/README.md) | ROS 2 패키지 `waffle_description`, `waffle_hardware`, `waffle_bringup` |
| [`twin/`](twin/README.md) | Shadow·Parallel mode, Foxglove·RViz 설정 |
| [`measure/`](measure/README.md) | 실물 측정 스크립트와 측정값 기록 |
| [`reports/`](reports/README.md) | 실물과 가상 봇 비교 보고서와 지금 상태 요약 |
| [`firmware/`](firmware/README.md) | 실물 OpenCR 펌웨어 업로드 |

ROBOTIS 원본 이름(펌웨어 `turtlebot3_ros2`, `turtlebot3_manipulation.ino`, 메시 `turtlebot3_waffle_pi`)은 그대로 두고, 이 저장소가 만든 것은 `waffle`로 시작한다.

```mermaid
flowchart LR
    subgraph ISAAC["Isaac Sim"]
        PHYS["관절 · IsaacImuSensor"]
        SENS["waffle.sensors<br/>LiDAR · D435"]
        OPENCR["가상 OpenCR<br/>(펌웨어 원본)"]
        PHYS <-->|"서보 setpoint / 관절 상태 · IMU"| OPENCR
    end
    subgraph SBC["SBC (실물과 같음)"]
        HW["ros2_control<br/>waffle_hardware"]
    end
    subgraph ROS["ROS 2 topic"]
        T1["/cmd_vel · /odom · /imu<br/>/joint_states · arm/gripper controller"]
        T2["/clock · /scan · /camera/color/image_raw<br/>/camera/aligned_depth_to_color/image_raw<br/>/pi_camera/image_raw · /tf_static"]
    end
    OPENCR <-->|"PTY /tmp/vopencr<br/>DYNAMIXEL Protocol 2.0"| HW
    HW <--> T1
    SENS --> T2
```

가상 봇은 Isaac의 물리 시간으로 돈다(`/clock`). 실물과 같은 부분(SBC 쪽 ROS 스택, OpenCR 펌웨어)은 그대로 쓰고, 실물의 하드웨어 자리(서보, IMU, LiDAR, D435)만 Isaac이 맡는다.

## 준비

```bash
git clone https://github.com/cowsjh/virtual-waffle-rmx52.git waffle-rmx52 && cd waffle-rmx52 && git lfs pull
```

```bash
exts/waffle.vopencr/native/build.sh
```

ROS 2 패키지 (`ros2_ws/src/`). 그 밖의 의존성은 모두 `/opt/ros/lyrical` apt 패키지다.

| 패키지 | 내용 |
| --- | --- |
| `waffle_description` | `model/waffle.urdf`·`model/meshes`(Isaac asset과 공유) + ros2_control xacro |
| `waffle_hardware` | OpenCR(ID 200) control table을 읽고 쓰는 ros2_control plugin (실물·가상 공통) |
| `waffle_bringup` | `robot.launch.py`(controller·LiDAR·D435), `move_group.launch.py`(MoveIt), `config/` |

의존성과 빌드:

```bash
sudo apt install ros-lyrical-dynamixel-sdk ros-lyrical-coin-d4-driver
```

```bash
(cd ros2_ws && source /opt/ros/lyrical/setup.bash && colcon build)
```

## Isaac Sim 실행

모든 터미널에서 먼저 ROS 2 Lyrical을 source한다.

```bash
source /opt/ros/lyrical/setup.bash
```

GUI로 실행 (기본 씬 `on_the_box`):

```bash
~/IsaacSim_venv/bin/python sim/run_virtual.py
```

바닥 씬을 headless로 실행:

```bash
~/IsaacSim_venv/bin/python sim/run_virtual.py scene --headless
```

로그에 `[waffle.vopencr] board powered on`이 뜨고 약 8초 뒤 펌웨어 부팅이 끝난다.

`run_virtual.py` 인자:

| 인자 | 하는 일 |
| --- | --- |
| `[scene]` | `sim/` 안의 씬 이름 또는 `.usda` 경로. 기본 `on_the_box`: 몸체만 받치는 상자(0.30 × 0.20 × 0.10 m) 위, 바퀴는 떠 있음 (바퀴·parallel 시험). `scene`: 바닥 |
| `--headless` | 창 없이 실행. 뷰포트를 그리지 않는다 |
| `--fast` | 실시간 상한을 끈다 (데이터 수집용) |
| `--command-delay 0.025` | 서보 명령을 그만큼 늦게 적용한다. 실물 bringup을 Pi에서 돌릴 때의 Wi-Fi·Pi 경로 지연(바퀴 반 속도까지 실물 87–106 ms, sim 60–80 ms → 25 ms를 넣으면 85–110 ms) |
| `--shadow` | 가상 OpenCR 대신 실물 상태를 따라가는 shadow mode (`twin/README.md`) |

### 시간

| 무엇 | 쓰는 시간 |
| --- | --- |
| Isaac 물리 | 200 Hz, 앱 갱신 한 번에 10 ms (`sim/scene.usda`, `sim/run_virtual.py`) |
| `/clock` | 가상 OpenCR의 보드 시계(물리 시간)를 `waffle.sensors`가 앱 갱신마다(10 ms) 센서 메시지 바로 앞에 publish. stamp가 `/clock`보다 앞서지 않는다. Stop → Play에도 되돌아가지 않는다 |
| 가상 OpenCR 펌웨어 | 물리 시간 (millis, 서보 profile, 10 ms 서보 read) |
| `mode:=virtual` bringup, MoveIt | `use_sim_time` (controller_manager 100 Hz도 sim 시간 기준) |
| LiDAR·카메라 stamp와 주기 | 물리 시간 (카메라는 60/70 ms가 번갈아 평균 15 Hz) |

그래서 GUI나 카메라 렌더링 때문에 Isaac이 실시간보다 느려도 로봇 쪽 타이밍은 실물과 같다. 느려진 만큼 전체가 천천히 돌 뿐이다. 실제 속도는 `run_virtual.py`가 10초마다 찍는 `real-time factor`로 본다. 기본은 실시간을 넘지 않고, `--fast`를 주면 상한 없이 돈다.

이 노트북(RTX 5060 8 GB)에서 상한 없이 잰 headless 속도 (2026-12-01):

| 상태 | 실시간의 몇 배 |
| --- | --- |
| 구독 없음 | 2.18 |
| `/scan` 구독 | 1.14 |
| 컬러 카메라 구독 | 0.78 |
| GUI | 0.49 (2026-11-30 측정, 이후 개선 전) |

LiDAR와 카메라는 누가 구독할 때만 렌더링한다. 카메라를 구독하면 실시간보다 느려진다. 그래도 로봇 쪽 타이밍은 sim 시간이라 맞지만, 실물과 나란히 돌리는 parallel mode에서는 sim이 뒤처진다.

속도를 정한 것들:
- 깨어 있는 로봇의 물리가 업데이트당 약 5 ms를 썼다. 원인은 URDF importer가 넣은 관절 솔버 반복 32회였다. 8회로 낮췄다(`build_robot.py` `ARTICULATION_ITERATIONS`). 팔·잡기·바퀴 점검과 measure arm·stiction 결과는 32회와 같았다.
- 가상 OpenCR이 `isaacsim.core.experimental` Articulation wrapper로 physics step마다 10번 넘게 호출했다(호출당 15–80 µs). `omni.physics.tensors` numpy view로 바꾸고 한 step에 값마다 한 번씩만 보낸다(step당 약 0.9 ms → 0.25 ms).
- 물리가 자세를 USD 대신 Fabric에 쓴다(`run_virtual.py`, 업데이트당 약 0.7 ms 절약). USD prim은 실행 중에 원래 자세 그대로 남는다.

`mode:=virtual`에 붙이는 노드(MoveIt, 직접 띄운 노드, `ros2 bag record`)도 `use_sim_time:=true`로 띄운다. 그렇지 않으면 stamp와 시간 계산이 어긋난다.

## SBC 쪽 ROS 스택

```bash
source ros2_ws/install/setup.bash
```

| `mode:=` | OpenCR | LiDAR·D435 |
| --- | --- | --- |
| `virtual` | Isaac 가상 보드 `/tmp/vopencr`, `use_sim_time` | Isaac `waffle.sensors` |
| `hardware` (기본) | 실물 `/dev/ttyACM0` (`opencr_port:=`) | `coin_d4_driver` (`lidar_port:=`, 기본 `/dev/ttyUSB0`), `realsense2_camera`, Pi camera `camera_ros` |
| `mock` | 없음 (mock_components, IMU 없음) | 없음 |

Isaac 가상 봇:

```bash
ros2 launch waffle_bringup robot.launch.py mode:=virtual
```

controller가 올라오면 팔이 5초 동안 stow로 간다(`stow:=false`면 그대로 둔다). bringup을 꺼도 서보 torque는 유지되고 바퀴만 멈춘다. torque는 12 V 스위치로 끈다. 팔이 처진 자세에서 bringup해도 stow로 돌아오도록 URDF 관절 범위가 처진 자세를 포함한다(joint2 하한 -2.1, joint3 상한 1.55 rad). MoveIt은 원래 범위 안에서만 계획한다(`config/joint_limits.yaml`). 가상 봇도 펌웨어가 서보 torque를 끄면 관절 drive가 풀려 팔이 처진다.

Isaac을 Stop → Play하면 로봇은 처음 자세로 돌아가지만 보드는 켜진 채로 남는다. 서보는 ros2_control이 마지막으로 보낸 목표로 profile 속도로 돌아가고, 바퀴 encoder 값과 `/clock`은 이어진다. bringup을 다시 띄울 필요는 없다.

`/clock`이 30초 안에 안 오면 launch가 원인을 출력한다(Isaac이 Play 중인지, `waffle.sensors`가 rclpy를 불러왔는지).

실물 로봇 (`stereo:=true`: D435 infra 1·2 켜고 emitter 끔):

```bash
ros2 launch waffle_bringup robot.launch.py
```

하드웨어 없이 ROS 스택만:

```bash
ros2 launch waffle_bringup robot.launch.py mode:=mock
```

화면에는 `bringup_status.py`의 확인 줄만 나온다: 보드·서보(`/joint_states` 주기, 관절 수), IMU, LiDAR, 카메라 color·depth, odometry, 컨트롤러 활성, 팔 stow. 다 되면 초록 `==== BRINGUP READY ====`, 실패가 있으면 노란 줄에 실패한 항목이 나온다. 다른 노드의 시작 정보(컨트롤러 로딩, joint limiter 설정, spawner, 카메라 장치 정보)는 launch 로그 파일에만 남고, 경고·오류와 보드의 IMU 보정 안내는 화면에 나온다. diff_drive_controller는 명령이 없는 동안 1초마다 내던 "Velocity command timed out" 경고를 숨기려고 오류만 보인다.

MoveIt (선택):

```bash
ros2 launch waffle_bringup move_group.launch.py
```

Isaac 가상 봇에는:

```bash
ros2 launch waffle_bringup move_group.launch.py use_sim_time:=true
```

## 확인

컨트롤러:

```bash
ros2 control list_controllers
```

topic 목록:

```bash
ros2 topic list
```

LiDAR (10 Hz):

```bash
ros2 topic hz /scan
```

카메라 (15 Hz, 구독해야 렌더링 시작):

```bash
ros2 topic hz /camera/color/image_raw
```

```bash
ros2 topic hz /camera/aligned_depth_to_color/image_raw
```

```bash
ros2 topic hz /pi_camera/image_raw
```

IMU (정지 시 linear_acceleration z ≈ 9.8, angular_velocity는 0: 펌웨어가 0.18°/s 이하를 0으로 자른다):

```bash
ros2 topic echo /imu --once
```

카메라 TF (`virtual`·`mock`은 전부 URDF의 nominal 값, `hardware`는 `camera_link` 아래를 realsense2_camera가 공장 보정값으로 publish한다):

```bash
ros2 topic echo /tf_static --once
```

주행 (0.1 m/s 전진):

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"
```

```bash
ros2 topic echo /odom --field twist.twist.linear.x
```

팔 (2초 동안 이동):

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [joint1, joint2, joint3, joint4], points: [{positions: [0.5, -1.0, 0.8, 0.3], time_from_start: {sec: 2}}]}}"
```

그리퍼 (m, 손가락 하나의 위치: -0.0063 닫힘 끝, 0.0229 열림):

```bash
ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [gripper_left_joint], points: [{positions: [0.0229], time_from_start: {sec: 1}}]}}"
```

## 실물 로봇 (Pi)

Pi(`pa09`)에서 bringup을 돌리고, PC는 같은 domain으로 붙는다(`~/autobot_env`: Fast DDS, domain 8, Pi를 static peer로).

Pi 처음 설치:

Pi camera driver(`camera_ros`, libcamera 기반). 설치 뒤 `cam -l`(`libcamera-tools`)에 `imx219`가 보여야 한다:

```bash
sudo apt install ros-lyrical-camera-ros libcamera-tools
```

```bash
git clone https://github.com/cowsjh/virtual-waffle-rmx52.git ~/git/virtual-waffle-rmx52 && cd ~/git/virtual-waffle-rmx52/ros2_ws && source /opt/ros/lyrical/setup.bash && colcon build
```

갱신 (패키지 이름이 바뀐 뒤에는 `build install log`를 지우고 빌드한다):

```bash
cd ~/git/virtual-waffle-rmx52 && git pull && cd ros2_ws && source /opt/ros/lyrical/setup.bash && colcon build
```

```bash
source ~/git/virtual-waffle-rmx52/ros2_ws/install/setup.bash && ros2 launch waffle_bringup robot.launch.py
```

실물과 가상 봇을 같은 명령으로 나란히 돌려 비교하려면 [twin/README.md](twin/README.md)의 Parallel mode(`twin/parallel_on_box.sh`)를 쓴다. 실물 topic은 Wi-Fi를 건너서 수백 ms씩 몰려 올 수 있다(twin/README.md "Wi-Fi").

## 그 밖의 실행

물리 없이 가상 OpenCR만 (서보가 setpoint를 바로 따라감). Isaac이 없으니 펌웨어는 실제 시계로 돌고 `/clock`이 없다:

```bash
(cd exts/waffle.vopencr && python3 -m waffle.vopencr.native --port /tmp/vopencr)
```

이때 bringup은 `use_sim_time:=false`로 띄운다:

```bash
ros2 launch waffle_bringup robot.launch.py mode:=virtual use_sim_time:=false
```

sim 동작 점검 (headless, ROS 스택 없이 가상 OpenCR에 직접 붙는다. `source /opt/ros/lyrical/setup.bash` 뒤 `~/IsaacSim_venv/bin/python`으로 실행):

| 스크립트 | 확인하는 것 |
| --- | --- |
| `sim/checks/board.py` | Stop → Play 뒤 목표 자세와 바퀴 encoder 유지, torque off/on |
| `sim/checks/grasp.py` | 3 cm 큐브를 잡아 50 mm 들고 5초 유지 (`CUBE_FRICTION=`) |
| `sim/checks/wheels.py` | 팔을 움직일 때 제자리 유지, 0.1 m/s 응답과 3초 주행 거리 (`LIFT=1`: 바퀴 띄움) |
| `sim/checks/arm_hold.py` | stow와 수평 자세를 위·아래에서 접근해 유지할 때 관절 오차와 전류 |

Parallel mode의 stamp 정렬 테스트 (ROS만 있으면 된다):

```bash
(cd twin && python3 test_parallel_align.py)
```

펌웨어 계약 테스트:

```bash
python3 exts/waffle.vopencr/tests/test_contract.py
```

`model/waffle.urdf`·`model/waffle.srdf`를 고친 뒤에는 두 쪽을 다시 빌드한다. Isaac asset (물리값·센서 변경 때도):

```bash
~/IsaacSim_venv/bin/python sim/build_robot.py
```

ROS 패키지:

```bash
(cd ros2_ws && source /opt/ros/lyrical/setup.bash && colcon build)
```

실물 OpenCR 펌웨어 업로드. vendored 펌웨어에 `exts/waffle.vopencr/native/waffle.patch`(10 ms 갱신, 서보 read 합치기, 가속도 offset 보정)를 적용해 올린다. 가상 board도 같은 패치로 빌드된다. 가속도 offset은 이 로봇 OpenCR 값(`flash.sh`의 `IMU_ACC_BIAS`)이라 보드를 바꾸면 다시 잰다(`measure/README.md`). bringup을 끄고 올리며, 올리는 동안 torque가 풀린다:

```bash
firmware/flash.sh /dev/ttyACM0
```

다른 보드 (ADC count, 1 count = 0.000599 m/s²):

```bash
IMU_ACC_BIAS="262 -144 1058" firmware/flash.sh /dev/ttyACM0
```

## 실측과 sim 보정

- `measure/`: 실물에서 잰 값과 반영 위치. `measure/scripts/run.py`가 rosbag을 녹화하며 정해진 동작을 돌리고(`arm`, `wheel`, `wheel_full`, `stiction`, `drive`, `gripper`, `weight` 추로 관절 강성, `spin` 제자리 회전으로 바퀴 간격), `analyze.py`, `wheel_full.py`, `weight.py`, `spin.py`가 분석한다. `--twin`을 붙이면 같은 명령이 Parallel mode의 가상 봇에도 간다. [measure/README.md](measure/README.md)
- `reports/`: 실물과 가상 봇 비교 보고서. 팔 보정은 [reports/2026-11-29 sim arm calibration.md](reports/2026-11-29%20sim%20arm%20calibration.md), 기어 마찰은 [reports/2026-11-30 arm gear friction.md](reports/2026-11-30%20arm%20gear%20friction.md)
- `twin/`: 실물과 가상 봇을 실시간으로 비교한 결과(바퀴·팔·텔레옵·LiDAR). [twin/README.md](twin/README.md)
