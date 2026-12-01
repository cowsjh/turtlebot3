# twin: Shadow · Parallel mode

실물 로봇과 Isaac 가상 로봇을 실시간으로 잇는 도구다. 지금까지 sim은 실측 bag으로 손으로 보정한 "Digital Model"이었다. 여기 있는 두 모드가 그 위에 실시간 연결을 더한다.

| 모드 | 데이터 흐름 | 무엇을 보나 |
| --- | --- | --- |
| Shadow | 실물 상태 → sim (덮어쓰기) | 실물 자세를 sim이 그대로 따라 한다. sim 센서가 실물 자세에서 본 장면(`/twin/scan`)을 실물 센서(`/scan`)와 겹쳐 본다. 로봇 자세를 강제로 맞추므로 차이가 나면 원인은 **환경**(미로 배치)이다 |
| Parallel | 실물 명령 → sim, 결과 비교 | 같은 명령을 받은 두 로봇이 얼마나 다르게 움직이는지 실시간으로 잰다. sim은 끝까지 보정하지 않는다. 보정하면 재려는 차이를 지우게 된다 |

Digital Twin(양방향)은 parallel에 보정(재동기화)을 더한 것이다. 아직 없다 (아래 "다음 단계").

## 구조

```text
twin/
├── README.md            이 문서
├── parallel.py          Parallel mode: 두 ROS domain을 한 프로세스에서 잇는 중계·비교 노드
├── view.launch.py       시각화: twin용 robot_state_publisher, foxglove_bridge, (선택) RViz
├── foxglove_layout.json Foxglove 레이아웃: 3D(실물 + twin), plot 4개
├── twin.rviz            RViz 설정: 실물·twin 모델, /scan · /twin/scan
└── logs/                parallel.py CSV (git 제외)
exts/turtlebot.shadow/   Shadow mode: Isaac 안에서 실물 /joint_states · /odom을 따라가는 Kit extension
twin/parallel_on_box.sh  상자 위 parallel 시험: sim 쪽(Isaac + bringup, domain 30)을 띄우고 parallel.py 실행
sim/run_virtual.py       [scene] (기본 on_the_box), --shadow, --command-delay (Pi 경로 지연)
sim/on_the_box.usda      상자 위 로봇 씬: 상자가 몸체만 받치고 바퀴는 떠 있음
```

ROS domain 배치:

| | domain | 실행 위치 |
| --- | --- | --- |
| 실물 (Pi bringup) | 8 (`~/autobot_env`) | Pi |
| Shadow mode Isaac | 8 (실물과 같음, 토픽은 `/twin/...`) | PC |
| Parallel mode sim (Isaac + bringup) | 30 (localhost) | PC |
| `parallel.py` | 8과 30 둘 다 | PC |
| Foxglove · RViz | 8 | PC |

## Shadow mode

```bash
source ~/autobot_env
```

```bash
~/IsaacSim_venv/bin/python sim/run_virtual.py scene --headless --shadow
```

- 가상 OpenCR 없이 `turtlebot.shadow`가 실물 관절 각도와 odom 위치를 physics 상태에 써 넣는다. 바퀴 각도는 ±π로 감아서 넣는다.
- 센서는 `/twin/scan`, `/twin/camera/...`, `/twin/clock`으로 publish한다. frame_id가 실물과 같아서 RViz·Foxglove에서 그대로 겹쳐 보인다.
- 실물 메시지가 0.5 s 넘게 끊기면 마지막 상태로 멈추고 로그를 남긴다. 다시 들어오면 이어서 따라간다.
- base 위치는 실물 odom 기준이라, 실물 바퀴가 미끄러지면(카펫) shadow도 odom이 믿는 위치에 선다.
- 속도: 상한 없이 1.69배, `/twin/scan` 10 Hz (scan 구독 + 실물 상태를 따라가는 중).

## Parallel mode

### 상자 위 시험 (실물 바퀴 띄움)

Pi에서 실물 bringup을 먼저 띄운다. 터미널 1에서 sim 쪽(Isaac `on_the_box` + `mode:=virtual` bringup, domain 30, localhost)을 띄우고 `parallel.py`를 돌린다. Ctrl-C로 끝내면 요약이 나오고 sim도 같이 꺼진다. 로그는 `twin/logs/`.

```bash
twin/parallel_on_box.sh
```

`parallel.py` 상태줄이 나오면 터미널 2에서 실물을 움직인다. 한 번에 하나씩 돌린다.

```bash
source ~/autobot_env && python3 measure/scripts/run.py wheel_full
```

```bash
source ~/autobot_env && python3 measure/scripts/run.py arm
```

Foxglove·RViz는 터미널 3에서 (아래 "시각화").

- 상자는 0.30 × 0.20 × 0.10 m. 폭 0.20 m가 양쪽 타이어 사이(0.27 m)보다 좁아 몸체와 뒤 캐스터만 받친다. 캐스터가 몸체 바닥보다 10 mm 낮아 앞쪽이 2.3° 숙인 채로 놓인다. 바퀴 아래 공간은 93 mm. 실물 상자 높이나 크기가 달라도 바퀴만 떠 있으면 결과는 같다.
- 바퀴가 떠 있으면 실물 odom도 바퀴 회전만으로 계산되므로 base 속도·드리프트 비교가 그대로 의미 있다(두 쪽 모두 바퀴 odom).

### 손으로 띄우기 (바닥 시험 등)

터미널 셋. sim은 domain 30, localhost로 띄운다(실물 네트워크로 새지 않게). 바닥에서 주행하는 실물과 비교하려면 씬을 `scene`으로 바꾼다.

```bash
ROS_DOMAIN_ID=30 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ~/IsaacSim_venv/bin/python sim/run_virtual.py on_the_box --headless --command-delay 0.025
```

```bash
ROS_DOMAIN_ID=30 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 launch turtlebot_bringup robot.launch.py mode:=virtual
```

```bash
source ~/autobot_env && python3 twin/parallel.py
```

- `--command-delay 0.025`는 실물 bringup이 Pi에서 돌 때의 Wi-Fi·Pi 경로 지연이다. 이 값을 넣으면 sim 바퀴의 반 속도 도달 시간이 85–110 ms로 실물(87–106 ms)과 맞는다.
- 시작하면 sim 팔·그리퍼를 실물 자세로 3초 동안 옮기고, sim 서보 profile을 기본값으로 돌린 뒤 중계를 시작한다.
- 중계 (실물 → sim):
  - `/cmd_vel`: sim 시계로 stamp를 다시 찍는다(diff_drive_controller가 명령 나이를 본다).
  - 팔·그리퍼: 실물 JTC의 `controller_state` reference를 위치만, 한 제어 주기(10 ms) 앞의 one-point 궤적으로 보낸다. MoveIt, `run.py`, teleop 무엇으로 움직여도 같다.
  - `/profile_controller/commands`: 서보 profile (raw step이 끈다).
- 비교 (20 ms마다, 0.6초 전 같은 측정 시각의 두 로봇 값): 메시지 header stamp로 시각을 맞추고 그 사이를 보간한다. 실물 메시지가 Wi-Fi에서 묶였다 한꺼번에 와도(최대 0.3–0.4 s) 같은 순간끼리 비교한다. 시계 차이는 각 쪽의 최근 5초 `도착 − stamp` 최솟값으로 잡는다(`test_parallel_align.py`).
  - 오차가 쌓이지 않는 값: 팔 관절, 그리퍼, 바퀴 속도, base 속도(odom twist).
  - 오차가 쌓이는 값: base 위치. odom은 속도를 적분해서 작은 차이도 계속 커진다. 그래서 10초 구간마다 기준점을 다시 잡고, 구간마다 벌어진 거리·각도로 잰다.
  - 한쪽이 0.5 s 넘게 끊기면 비교를 멈추고 "lost"로 센다. sim의 실시간 배율도 잰다(0.95 미만이면 경고).
- 출력:
  - 1초마다 상태줄
  - `twin/logs/<시각>_parallel.csv` (20 ms마다 실물·sim 값)
  - Ctrl-C로 끝내면 요약: 항목별 rms·최대, sim이 몇 ms 늦는지와 그때의 rms, 10초 구간 base 드리프트(중앙값·최악), 끊긴 시간
  - 실물 domain으로 `/twin/joint_states`, TF `odom → twin/base_footprint`, `/twin/error`

`/twin/error` (sensor_msgs/JointState, sim − 실물) 순서: 0–3 joint1–4 (°), 4 gripper (mm), 5–6 바퀴 속도 (rad/s), 7 base 속도 (mm/s), 8 base 회전 (°/s), 9 10초 구간 base 드리프트 (mm), 10 구간 방향 드리프트 (°).

## 시각화 (Foxglove · RViz)

실물 domain에서:

```bash
source ~/autobot_env && ros2 launch twin/view.launch.py
```

- Foxglove: 앱에서 `ws://localhost:8765`로 연결하고, Layout → Import로 `twin/foxglove_layout.json`을 불러온다.
  - 3D: 실물 로봇, twin 로봇(반투명 파란색, frame prefix `twin/`), `/scan`, `/twin/scan`
  - plot: 팔 실물 vs twin, twin − 실물 팔 오차, 바퀴 속도 실물 vs twin, base 속도 오차와 10초 구간 드리프트
  - `/joint_states` 인덱스는 joint_state_broadcaster 순서: 0 gripper_left, 1 gripper_right, 2–5 joint1–4, 6–7 wheel_left/right.
- RViz: `ros2 launch twin/view.launch.py rviz:=true`.
- 실물 robot_state_publisher는 실물 bringup이 돌린다. 이 launch는 twin용만 띄운다.
- 확인한 것 (bag 재생): foxglove_bridge가 `/twin/error`, `/twin/joint_states`, `/twin/robot_description`, `/tf`를 Foxglove 프로토콜(`foxglove.sdk.v1`)로 내보낸다. TF가 `odom → twin/link5`까지 이어진다. **레이아웃 파일을 Foxglove 앱에서 열어 보지는 못했다.**

## 렌더링·속도 점검 (2026-12-01, headless, 상한 없이)

| 상태 | 전 | 후 | 근본 원인과 조치 |
| --- | --- | --- | --- |
| 일반 sim, 구독 없음 | 1.09–1.15 | 2.18 | ① 관절 솔버 반복 32회(URDF importer 기본): 깨어 있는 로봇의 물리가 업데이트당 약 5 ms → 8회. 팔·잡기·바퀴 점검과 measure 결과가 32회와 같음 ② 가상 OpenCR이 experimental Articulation wrapper를 step마다 10번 넘게 호출(호출당 15–80 µs) → `omni.physics.tensors` numpy view, 값마다 한 번 ③ 물리 → USD 쓰기 → Fabric |
| 일반 sim, `/scan` 구독 | 0.78 | 1.14 | 위와 같음 |
| 일반 sim, 컬러 카메라 구독 | — | 0.78 | 카메라 렌더링 비용. parallel 중에 sim 카메라를 구독하면 sim이 실물보다 뒤처진다 |
| Shadow + `/twin/scan` 구독 | 0.69 (scan 1–2 Hz) | 1.69 (scan 10 Hz) | 200 Hz로 매 physics step 덮어쓰면서 Kit이 움직인 link를 매번 전파 → 새 메시지가 있을 때만 50 Hz로 쓰기, ROS 수신은 별도 스레드, shadow는 물리를 계산하지 않으므로 physics와 앱 업데이트를 60 Hz로 |

`/twin/scan`의 0 m 값은 버그가 아니었다. 센서 드라이버가 실물 LDS 드라이버(coin_d4_driver)처럼 반사 없음을 0으로 낸다.

## bag 재생으로 확인한 것 (2026-12-01)

| 시험 | 결과 |
| --- | --- |
| Parallel, 팔 (`2026-11-29_154634_arm`) | sim 팔 오차 rms joint1 0.25°, joint2 1.0°, joint3 1.2°, joint4 0.37°. sim이 40–80 ms 늦고, 그만큼 맞추면 0.15–0.88°. 늦는 만큼은 중계 경로(실물 reference → parallel.py → sim JTC) 몫이다 |
| Parallel, 바퀴 (`2026-11-30_224805_wheel_full`, sim `--lift`) | 중계 정상. 1.82 rad/s 구간에서 실물 바퀴는 멈췄고(bag을 녹화할 때의 이전 plugin) sim은 돌았다. 그 차이가 바퀴 속도와 base 회전 오차로 바로 보였다 |
| Shadow | 실물 odom·관절을 따라감, 메시지 지연 0–4 ms, `/twin/scan` 10 Hz |

## 실물 상자 위 parallel (2026-12-01, `parallel_on_box.sh`)

| 시험 | 결과 |
| --- | --- |
| `wheel_full` (수정 전, `111707`) | sim 바퀴가 step 뒤 수 초 동안 1–7 % 빨랐다(가상 OpenCR 바퀴 적분 항의 windup). 끝난 뒤 방향 3.2° 차이 |
| `wheel_full` (수정 후, `121510`) | 정속 비 1.000–1.014, 지연 0 ms, 끝난 뒤 방향 0.37° · 위치 28 mm 차이(TF `base_footprint → twin/base_footprint`) |
| `arm` (`121510`) | rms 0.37–0.46°, 최대 2.6–3.6°. sim이 60 ms 늦고(중계 경로), 맞추면 0.11–0.30°. sweep 오차는 올림·내림 대칭(지연만). 정지 뒤 joint2·3이 0.2–0.6° 더 처짐 |
| LiDAR 정면 면 550 mm (줄자) | 실물 550.9–551.7 mm, sim 550.0 mm. 면 방향은 실물이 2.7° 더 돌아 있음(면 놓은 각도인지 LiDAR 장착 yaw인지 미구분) |

## 다른 사람들은 어떻게 하나 (조사)

- **3단계 구분** (Kritzinger et al., 2018): Digital Model(연결 없음) → Digital Shadow(실물 → 가상 자동) → Digital Twin(양방향 자동).
- **Isaac Sim + ROS 2 미러링**: 실물 드라이버의 `/joint_states`를 Isaac이 구독해 같은 자세를 만드는 방식이 표준이다. teleop 프레임워크(TELESIM, IMMERTWIN, RoboTwin)도 같은 구조다.
- **Parallel로 얻는 것**: 같은 입력에 대한 sim과 실물의 차이가 평소 범위를 벗어나는 순간을 이상 상태로 잡는다(고장 감지, 예지 정비). 차이 자체가 sim-to-real gap의 연속 측정값이다.
- **시간 동기화가 핵심 문제** (Frasheri et al., 2023): 오래된 메시지(max age 초과)는 버린다. 어긋나면 Twin을 Shadow로 낮췄다가 다시 맞춰지면 되돌린다. `parallel.py`의 "lost" 처리와 sim 실시간 배율 경고가 같은 생각이다.
- 정리 노트: OWL `Digital Twin과 Shadow·Parallel mode`.

출처:
- [IMMERTWIN (arXiv 2409.08964)](https://arxiv.org/abs/2409.08964)
- [TELESIM (arXiv 2309.10579)](https://arxiv.org/abs/2309.10579)
- [RoboTwin (arXiv 2506.01027)](https://arxiv.org/abs/2506.01027)
- [A Comprehensive Review of Digital Twin — Part 1 (arXiv 2208.14197)](https://arxiv.org/abs/2208.14197)
- [Foxglove 3D panel 문서](https://docs.foxglove.dev/docs/visualization/panels/3d)
- [Foxglove ROS 2 시작 문서](https://docs.foxglove.dev/docs/getting-started/frameworks/ros2)
- Frasheri et al., "Addressing Time Discrepancy between Digital and Physical Twins", Robotics and Autonomous Systems (2023)
- Kritzinger et al., "Digital Twin in manufacturing: A categorical literature review and classification", IFAC-PapersOnLine (2018)

## 다음 단계

1. ~~실물 시험~~ (2026-12-01, 위 표). Foxglove 레이아웃 앱에서 확인함(실물 URDF layer 추가).
2. 중계 지연 40–80 ms 줄이기 (근본): 명령을 내는 프로그램(teleop, VLA 정책)이 실물과 sim에 **동시에** publish하는 fan-out. reference를 받아 다시 보내는 중계보다 한 단계 짧다.
3. 자동 재동기화 (Twin): base 구간 드리프트가 임계값을 넘거나 미로 안에서 sim이 다른 곳에 있으면 sim base를 실물 odom 위치로 옮기고, 옮긴 양을 모델 오차로 기록한다. 이때부터 양방향 twin이다.
4. 실물 `/scan`이 반사 없음을 0으로 내는지 inf로 내는지 확인 (sim 드라이버는 0).
