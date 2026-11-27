# turtlebot — 가상 봇

TurtleBot3 Waffle Pi + OpenMANIPULATOR-X 로봇을 하드웨어 경계에서 시뮬레이션하는 셋업이다. 원칙은 세 가지다.

- **SBC는 그대로 돈다.** 가상 봇은 실물과 같은 인터페이스를 낸다(OpenCR USB 시리얼 자리에 PTY `/tmp/vopencr`, LiDAR·D435 드라이버 자리에 같은 ROS topic). 그 위의 ROS 스택(예: `turtlebot3_manipulation_hardware` 플러그인과 컨트롤러)은 실물용 그대로 붙고, 포트 이름과 센서 드라이버를 띄우지 않는 것만 다르다.
- **시뮬은 OpenCR(펌웨어 + 보드 하드웨어)과 물리를 대신한다.**
- **펌웨어는 다시 쓰지 않는다.** 실물에 올라가는 C++ 펌웨어(`turtlebot3_manipulation.ino` + `turtlebot3_ros2` + Dynamixel2Arduino + IMU 라이브러리)를 수정 없이 호스트에서 컴파일한다. 하드웨어에 닿는 부분(Arduino core, USB, DYNAMIXEL 버스, IMU 칩의 SPI)만 바꾸고, 그 끝을 Isaac API에 연결한다.

```
SBC (실물과 같음)                 가상 OpenCR = libvopencr.so                          Isaac (Kit extension)
ros2_control                      ┌ 펌웨어 원본 (vendor/, 수정 없음) ┐
 └ TurtleBot3Manipulation  ─PTY─▶ │ USBSerial ─ Slave(ID 200)        │
    SystemHardware                │ Serial3 ── Master ──▶ XM430 ×7 ──┼─ setpoint ──▶ joint drive target
    └ DynamixelSDK                │ SPI_IMU ── cIMU ◀── ICM-20648 ◀──┼─ IMU ◀─────── IsaacImuSensor
                                  └ HAL (hal/): 시간·핀·PTY·서보·칩 ┘   ◀── present ── joint state
```

절대 경로가 없으므로 폴더째 clone·복사해서 어느 머신에서든 쓴다.

## 폴더

| 경로 | 내용 |
|---|---|
| `model/turtlebot.urdf`, `model/meshes/` | 로봇 URDF(xacro 펼친 것)와 메시. 메시 경로는 URDF 기준 상대 경로 |
| `model/turtlebot.srdf` | 이 로봇의 MoveIt SRDF(기준 파일): group `arm`·`gripper`, 상태 `stow`(시뮬 시작 자세와 같음)·`open`·`close`, D435 마운트를 포함한 충돌 무시 쌍. MoveIt `move_group`에 이 파일을 SRDF로 넘긴다. MoveIt Setup Assistant는 ROS 패키지만 열므로, 다시 만들 때는 MoveIt config 패키지에서 생성해 이 파일로 옮긴다 |
| `sim/turtlebot/` | **로봇 자산.** Isaac URDF importer + asset transformer 표준 레이아웃. 장면은 진입점 `turtlebot/turtlebot.usda`만 참조하면 로봇 물리가 따라간다 |
| `…/turtlebot.usda` | 진입점: `payloads/base.usda` 참조 + variantSet `Physics`(none / physics / physx / mujoco, 기본 physx) |
| `…/payloads/base.usda`, `robot.usda` | 링크 계층, Isaac robot schema |
| `…/payloads/geometries.usd`, `instances.usda`, `materials.usda` | 메시(instanceable), 외형 |
| `…/payloads/sensors.usda` | 센서. URDF frame 이름 그대로의 Xform 아래에 둔다: `imu_link/imu`(IsaacImuSensor, 가상 OpenCR의 IMU 칩이 읽음), `base_scan/lidar`(RTX LiDAR, LDS-03 사양: 360°, 10 Hz, 400점, 0.05~12 m), `camera_{color,depth}_optical_frame/camera`(D435, 640×480, fx 615·385 px는 실측 전 대표값). 실물 기본 launch처럼 color·depth·aligned depth만 내고 IR(infra1/2)은 내지 않는다. aligned depth는 color 카메라에서, raw depth는 depth frame(왼쪽 IR 위치)에서 나온다. 잡음: IMU는 ICM-20648 데이터시트(펌웨어 DLPF 51/50 Hz 기준 백색 잡음, 전원 켤 때마다 bias), LiDAR는 RTX `rangeAccuracyM`(σ 약 10 mm), depth는 스테레오 오차 모델 σ = z²·0.08/(fx_IR·B) |
| `…/payloads/poses.usda` | named pose(Isaac Robot Poser): `stow`(시작 자세와 같음), `opose`(관절 0). 손으로 만든 층이라 `build_robot.py`가 다시 빌드해도 보존한다. GUI에서 고칠 때는 이 층을 edit target으로 둔다. 진입점 `turtlebot.usda`에 저장한 내용은 다시 빌드할 때 사라진다 |
| `…/payloads/Physics/physics.usda` | 엔진 공통(UsdPhysics): 관절, 질량, drive, physics material과 binding. 바퀴 drive 2 Nm·s/rad·3 Nm, caster 0.1/0.08, 바퀴 0.9/0.8 |
| `…/payloads/Physics/physx.usda` | physics.usda + PhysX 전용: 바퀴 `maxJointVelocity` 462 deg/s(77 rpm), armature, 마찰 조합(caster `min`, 바퀴 `max`) |
| `…/payloads/Physics/mujoco.usda` | physics.usda + MuJoCo 전용(importer 생성 그대로) |
| `sim/build_robot.py` | `model/turtlebot.urdf`에서 `sim/turtlebot/`을 다시 만들고 위 물리값을 각 층에 쓴다. 값의 원본과 근거(XM430-W210 사양, 마찰은 추정값·실측 전)는 이 스크립트에 있다. URDF나 값을 바꾸면 이걸 다시 돌린다 |
| `sim/scene.usda` | 장면: 교실 HDRI(DomeLight) + 바닥(25 m × 25 m, 마찰 0.85/0.7). 로봇은 `./turtlebot/turtlebot.usda` 참조. render 30 Hz(`timeCodesPerSecond`, D435 주기), physics 60 Hz(frame당 substep 2). |
| `sim/assets/` | 장면 텍스처: `HDRI/class_room_03_4k.exr`, `texture/class_room_floor/` |
| `sim/run_isaac.py` | extension을 켜고 장면을 열어 Play하는 실행 스크립트(headless 가능) |
| `exts/turtlebot.sensors/` | Kit extension: SBC의 USB 센서 드라이버(`coin_d4_driver`, `realsense2_camera`) 대신. `ros:topics` 속성이 있는 LiDAR·카메라 prim을 찾아 Lyrical `rclpy`로 같은 topic을 발행한다(wall clock stamp) |
| `exts/turtlebot.vopencr/` | Kit extension: 가상 OpenCR |
| `…/native/vendor/` | 펌웨어와 라이브러리 원본. `VENDOR.sha256`로 원본과 같은지 빌드 때마다 검사 |
| `…/native/hal/` | 호스트 HAL: `Arduino.h`·`variant.h`·`SPI.h`(OpenCR core 대체), `hal.cpp`(시간·핀·USB PTY·ICM-20648 레지스터), `servo_bus.cpp`(XM430 7개, Protocol 2.0 wire 수준), `api.cpp`(전원·펌웨어 스레드·C API) |
| `…/turtlebot/vopencr/` | `native.py`(ctypes), `extension.py`(Isaac 쪽 하드웨어: 서보 ↔ 관절, IMU 칩 ↔ IsaacImuSensor) |
| `firmware/flash.sh` | 실물 OpenCR 펌웨어 빌드·업로드(vendor 소스 − 부팅 멜로디·전원 끌 때 경고음, arduino-cli) |
| `…/tests/test_contract.py` | 공식 DynamixelSDK로 펌웨어 동작을 검사하는 계약 테스트 |

## 필요한 것

이 레포는 다른 레포에 의존하지 않는다.

- Isaac Sim 6.2 Python 환경(아래 예시는 `~/IsaacSim_venv`).
- ROS 2 Lyrical 기본 설치(`/opt/ros/lyrical`): `turtlebot.sensors`가 `rclpy`와 `sensor_msgs`를 쓴다. Isaac Python과 같은 3.12라 그대로 import된다.
- g++(C++17): 가상 보드 빌드.
- 계약 테스트만: DynamixelSDK Python(`pip install dynamixel-sdk`, 또는 ROS `dynamixel_sdk` 패키지).
- 대용량 파일(`*.usda`, `*.usd`, `*.stl`, `*.exr`, `*.png`)은 Git LFS. clone 후 `git lfs pull`.

## 인터페이스 (SBC 쪽이 붙는 곳)

| 실물 | 가상 봇 |
|---|---|
| OpenCR USB 시리얼(`/dev/ttyACM0`) | PTY `/tmp/vopencr`(Kit 설정 `exts."turtlebot.vopencr".port`). DYNAMIXEL Protocol 2.0, OpenCR ID 200, 펌웨어 `V221004R1`의 control table 그대로 |
| LDS-03 + `coin_d4_driver` | `/scan`(`LaserScan`, SensorDataQoS) |
| D435 + `realsense2_camera`(align_depth on, infra off) | `/camera/color/image_raw`, `/camera/depth/image_rect_raw`, `/camera/aligned_depth_to_color/image_raw`, 각 `camera_info` |
| TF | frame 이름은 `model/turtlebot.urdf`와 같다. 로봇 몸체 TF는 SBC 쪽 `robot_state_publisher`가 낸다. 카메라 내부 frame(`camera_link` → `camera_{color,depth}_frame` → `_optical_frame`)은 실물에서 `realsense2_camera`가 내듯 `turtlebot.sensors`가 `/tf_static`으로 낸다 |
| 시간 | 모든 stamp가 wall clock. SBC 쪽은 `use_sim_time` 없이 실물처럼 돈다 |

## 빌드

```bash
exts/turtlebot.vopencr/native/build.sh
```

## 실행

### Isaac Sim 위에서

Isaac은 ROS 2 Lyrical을 source한 터미널에서 띄운다(`turtlebot.sensors`가 `rclpy`를 쓴다).

```bash
source /opt/ros/lyrical/setup.bash
```

```bash
~/IsaacSim_venv/bin/python sim/run_isaac.py
```

GUI에서는 Window > Extensions에서 `exts/` 폴더를 추가하고 "TurtleBot virtual OpenCR"과 "TurtleBot sensor drivers"를 켠 뒤, `sim/scene.usda`를 열어 Play한다. 첫 physics step에서 보드 전원이 켜지고(서보는 지금 관절 각도에서 시작), 펌웨어가 약 8초 동안 부팅한다(IMU 보정 2.56 s × 3). 로그에 `board powered on`이 보이면 SBC 쪽 ROS 스택을 `/tmp/vopencr`에 붙여 띄운다(위 "인터페이스" 표).

센서 topic: `/scan`(10 Hz, frame `base_scan`, 0~2π 400 bin, 점 없음 = 0), `/camera/color/image_raw`(`rgb8`), `/camera/depth/image_rect_raw`·`/camera/aligned_depth_to_color/image_raw`(`16UC1` mm), 각 `camera_info`(30 Hz). 카메라는 구독자가 있을 때만 렌더링한다(render product 하나가 약 10 fps를 쓴다). IMU는 가상 OpenCR을 거쳐 `/imu`로 나온다(실물과 같은 경로). 센서를 바꾸거나 추가할 때는 `sim/build_robot.py`의 `LIDAR`·`CAMERAS` 표를 고치고 asset을 다시 빌드한다.

Stop해도 보드는 켜진 채로 남는다(실물처럼). 다시 Play하면 서보가 초기화된 자세로 다시 맞춰진다. 펌웨어를 다시 부팅하려면 Isaac을 다시 켠다.

### 물리 없이 (서보가 setpoint를 바로 따라감)

```bash
(cd exts/turtlebot.vopencr && python3 -m turtlebot.vopencr.native --port /tmp/vopencr)
```

### 실물 OpenCR 펌웨어

실물 보드에도 가상 보드와 같은 vendor 소스(`V221004R1`)를 올린다. 두 곳만 바꿔 빌드한다. 부팅 멜로디(`setup()` 끝의 `sensors.makeMelody(1)`)를 빼고, 저전압 경고음은 전압이 5 V 이상일 때만 울리게 한다. 그래서 USB를 꽂은 채 12 V 스위치를 꺼도 울리지 않고, 실제 배터리 부족(5~11 V) 경고는 남는다. 가상 보드는 부저가 없으므로 vendor 원본 그대로다. Arduino IDE의 Serial Monitor를 닫고 실행한다.

```bash
firmware/flash.sh /dev/ttyACM0
```

### 계약 테스트

```bash
python3 exts/turtlebot.vopencr/tests/test_contract.py
```

## HAL이 대신하는 것

| 하드웨어 | 대체 |
|---|---|
| USB CDC (`Serial`) | pseudo-terminal(`/tmp/vopencr`) |
| DYNAMIXEL TTL 버스 (`Serial3`) | XM430 7개(바퀴 W210 ID 1·2, 팔 W350 ID 11~15): PING·READ·WRITE·SYNC_READ·SYNC_WRITE, control table, velocity·position profile. present 값은 Isaac 관절 상태 |
| ICM-20648 (`SPI_IMU`) | 레지스터 모델: WHO_AM_I, 가속도·자이로 데이터 레지스터(±2 g, ±2000 dps). 보정·축 매핑·Madgwick 자세는 펌웨어 IMU 라이브러리 원본이 계산 |
| 시간, 핀, LED, 부저, 배터리 ADC, 버튼, RC100 UART | 호스트 시계, 메모리, 배터리 12.0 V(`VOPENCR_BATTERY_V`), 입력 없음 |
| 디버그 UART (`SerialBT2`) | 로그 `[opencr fw] …` |

Isaac은 바퀴 joint 각도를 wrap해서 돌려준다. 실물 서보는 회전을 누적하므로 `extension.py`가 step마다 차이를 더해 multi-turn 엔코더로 만든다.

코드 안 `ponytail:` 주석이 일부러 단순화한 곳이다: 서보 profile 근사, 호스트 loop 주기(`VOPENCR_LOOP_US`, 기본 200 µs), 카메라 내부 파라미터 대표값, 그리퍼 링크 비(−0.015 m/rad).

## 검증 상태

- `tests/test_contract.py`(원본 펌웨어): 통과. 부팅 8.34 s, IMU 재보정 2.5 s, heartbeat 500 ms 끊김, 바퀴 126 units, 팔 profile, byte stuffing.
- 원본 펌웨어 + 실제 C++ 플러그인 end-to-end(물리 없이): 통과. 컨트롤러 5개 active, 팔·그리퍼 trajectory SUCCEEDED, `cmd_vel` 0.1 m/s → 0.0998 m/s.
- Isaac 6.2 headless + extension + 원본 펌웨어 + 실제 플러그인 end-to-end: 통과. 컨트롤러 5개 active, 팔 trajectory SUCCEEDED, `cmd_vel` 0.1 m/s × 4 s → 0.0993 m/s, odom 0.39 m(바퀴 2π wrap을 넘어 연속), 정지 IMU 가속도 (0, 0, 9.807, IsaacImuSensor → 펌웨어 → `/imu`).
- 센서 부하: color+depth+aligned 26.5 Hz / RTF 1.0. 변환은 worker 스레드에서 한다.
- 잡음: depth 1.833 m에서 σ 13.9 mm(모델 14.0 mm), `/imu` gyro 평균 0.06 dps(bias σ 1.67 dps를 펌웨어 부팅 보정이 제거), accel bias는 남는다(펌웨어가 보정하지 않음, 실물과 같음).
- 센서 topic(headless, `run_isaac.py` + SBC 쪽 구독): `/scan` 10.0 Hz, 카메라 3개 28~30 Hz, LiDAR 정면 벽 1.976 m·+21° 블록 0.87 m(기하 0.88 m, CCW 확인), depth 중심 1833 mm, color K fx 615. 센서를 켜도 RTF ≥ 1(render 30 Hz로 나눈 뒤; 60 Hz render에서는 0.76).
- 센서 prim(headless): IMU (0, 0, 9.807), LiDAR 351점·0.9° 간격·정면 벽 1.966 m(기하 1.971 m), depth 중심 1.833 m(기하 1.833 m). LiDAR 뒤쪽 ±21°는 팔 받침이 0.05 m 안쪽이라 점이 없다(실물 LDS-03 최소 거리와 같은 조건).
- 남은 차이: 팔 처짐(joint3 약 +30 mrad, Isaac drive 강성 20 Nm/rad). 마찰값은 실측 전(추정값).

## 이 셋업으로 드러난 실물 경로의 특성

- 플러그인의 팔 관절 velocity state는 실제 rad/s의 약 4.4배, 바퀴 velocity state는 rad/s 자리에 m/s 값이다(`RPM_TO_RAD_PER_SEC`, `RPM_TO_MS`). odom은 위치로 계산해 주행에는 영향이 없다.
- 바퀴 간격이 컨트롤러 0.288 m, 펌웨어 0.287 m로 다르다.
- 플러그인 `on_activate`의 IMU 재보정 쓰기는 펌웨어가 2.5 s 동안 응답하지 않아 `There is no status packet!`을 한 번 찍는다(실물과 같음).
