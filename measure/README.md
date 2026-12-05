# 실측

실물 로봇에서 잰 값을 모으는 곳이다. 잰 값은 아래 표의 "반영 위치"에 넣고, 이 표에 값과 날짜를 남긴다.

- 원시 데이터(rosbag)는 `measure/bags/`에 둔다. git에 올리지 않는다(`.gitignore`).
- bringup은 실물 기본값이다. OpenCR은 노트북 USB에 바로 꽂고 12 V를 켠 뒤 RESET을 누른다. 펌웨어는 부팅할 때만 서보를 찾고, USB나 12 V 하나만 뺐다 꽂아서는 다시 부팅하지 않는다.

```bash
ros2 launch waffle_bringup robot.launch.py
```

## 항목

| # | 항목 | 반영 위치 | 값 | 날짜 |
| --- | --- | --- | --- | --- |
| 1 | 카메라 intrinsic (fx, fy, cx, cy) | `sim/build_robot.py` `CAMERAS` (반영) | 606.29, 605.92, 323.38, 240.73 (640×480, distortion 0) | 2026-11-29 |
| 3 | Gear friction (joint1–4 Coulomb, viscous) | `exts/waffle.vopencr` `ARM_FRICTION_*` (반영, 11과 함께 방향별 모델) | Coulomb joint2 0.104, joint3 0.119 N·m (위·아래 반차). 방향별로 나누면 중력이 되돌리는 방향(back-drive) 0.48–0.60 × \|중력 torque\|, 들어 올리는 방향 약 0. joint1·4는 분해능(약 0.002 N·m) 아래. viscous는 음수로 나와 0 | 2026-11-30 |
| 4 | 명령–반응 지연, image–joint stamp 차이 | 카메라: `sim/build_robot.py` `CAMERA_LATENCY` D435 0.097 s, Pi camera 0.050 s (2026-12-03 `measure/scripts/camera_latency.py`, Wi-Fi ping 평균 7 ms. D435는 compressed·camera_info 모두 /joint_states보다 97 ms 늦게 도착, p10–p90 폭 10 ms 안. Pi camera는 14.5 ms지만 stamp가 노출·ISP 뒤의 노드 시각이라 촬영 지연이 빠짐 → `measure/scripts/camera_capture_delay.py`(팔을 Pi camera 앞으로 뻗고 joint1을 사인파로 흔들어, 그리퍼 테이프의 화면 위치와 /joint_states를 시간 맞춤)로 촬영 지연 약 35 ms (3회, 테이프 위치 29–40 ms, 방법 간 ±15 ms) → 14 + 35 ≈ 50 ms. 같은 방법으로 D435는 18–34 ms가 나와, D435 stamp가 그만큼 늦거나 방법이 그쪽으로 치우침(관절 위치 읽기 10 ms 주기 등). best effort에서 D435 compressed(JPEG 80, 80 KB)는 PC에 61 %만 도착, Pi camera(52 KB)는 98 % → JPEG 60으로 낮춘 뒤(프레임 53 KB, Pi camera 57 KB; sim D435는 렌더가 매끈해 같은 60에서 37 KB) D435 97 %(14.5 Hz) 도착, 지연 +94.7 ms로 그대로(같은 날, ping 평균 6 ms). 이전: 0.083 s(12-02, Wi-Fi 나쁠 때), 0.035 s(노트북·30 fps)). sim 확인(`camera_latency.py --sim-time`, 2026-12-03): D435 100 ms(97을 10 ms 업데이트 단위로 올림), Pi camera 50 ms, 영상 BEST_EFFORT KEEP_LAST(1). sim도 `<topic>/compressed`(JPEG: D435 60, Pi 80 / depth PNG)와 depth `compressedDepth`를 낸다(지연은 raw와 같음, image_transport republish로 depth 무손실 복원 확인). 팔·바퀴 지연은 설정 없음 | 100 Hz에서 팔 step 66–121 ms, 바퀴(띄움) 66–81 ms (50 Hz 때 107–154). 로봇 쪽(controller reference → 관절)만 보면 팔 raw 14 ms, step 55 ms 평균이고, sim(sim 시간, GUI)은 19 / 52 ms. Pi bringup은 step이 13 ms 더 길다. camera image가 joint보다 35 ms(Pi 58 ms) 늦게 도착(30 fps). 15 fps·Pi에서는 83 ms(`2026-12-02_152844_arm`, Wi-Fi 나쁠 때 1회). 바퀴: 서보 속도 PI를 sim에 넣음(`WHEEL_DAMPING` 0.041은 실물 띄운 바퀴 step 8개에 맞춘 P 항, 적분 항은 가상 OpenCR `WHEEL_I_STIFFNESS`, 현재 값은 14번). sim 띄운 바퀴는 board 쓰기부터 반 속도까지 50 ms, overshoot 5 %(실물은 cmd_vel stamp부터 66–81 ms 중 약 35 ms가 board 앞 경로, overshoot 없음). 바닥에서 0.1 m/s 3초 297 mm, 팔을 움직일 때 로봇 이동 1.9 mm(이전에는 바퀴가 위치를 못 잡아 굴렀다). 바닥 측정(7, 8) 때 실물 바닥 응답과 비교한다 | 2026-11-29 |
| 5 | 서보 bus 주기 | 가상 OpenCR 주기 (반영) | 펌웨어 패치 후 10 ms (read 주기와 같음, 더 세밀하게는 못 잼). USB 왕복 1회 약 2 ms. sim도 10 ms | 2026-11-29 |
| 6 | Stiffness, damping, armature | `ARM_STIFFNESS`, `ARM_DAMPING`, `ARM_ARMATURE`, `WHEEL_ARMATURE` (반영, Isaac 확인: `reports/2026-11-29 sim arm calibration.md`) | stiffness 약 20 N·m/rad (sim 18.9와 일치). damping 1.04, armature 0.0055 kg·m² (바퀴 0.0020): raw step 16개에 sim drive와 같은 마찰 없는 1자유도 모델을 맞춘 값, 위치 rms 0.10–0.42° (마찰 0.104/0.119를 넣고 맞춘 이전 0.90 / 0.0135는 이 모델에서 0.13–0.50°). 관절별 damping(joint1 0.97, joint2 1.15, joint3 0.99, joint4 1.02)은 rms가 0.06° 안에서만 바뀌고 joint1 overshoot(실물 8–11 %)를 못 만들어 공통값으로 둔다: 실물 joint1은 peak가 늦으면서 overshoot가 있어 스프링·damper 모델 밖이다. raw step peak 시각 joint1 0.38–0.62, joint2 0.22–0.24, joint3 0.19–0.22, joint4 0.25–0.33 s, overshoot 7.6·10–14·0.6–1.4·0–1.6 % | 2026-11-29 |
| 7 | 바퀴 반지름, track 폭 | 반지름 `model/waffle.urdf`·`controllers.yaml` 0.0325 (캘리퍼 65 mm, 반영), 간격 `controllers.yaml` `wheel_separation` 0.288 → 0.287 (반영), sim 바퀴 충돌 폭 18 mm 원통 → 2 mm 원통 (반영) | 책상에서 제자리 2바퀴 ×4, 왼쪽 상자 면 방향(LiDAR)과 gyro로 실제 회전(`run.py spin` + `spin.py`, `2026-12-01_175048_spin`): odom/실제 0.9966 (sd 0.0001), gyro 기준 0.998 → 실효 간격 0.2870 m. sim은 같은 시험에서 1.066(0.307 m처럼 돎): 폭 18 mm 평평한 원통 바퀴가 바깥 모서리로 닿았다(캐스터 마찰 0에도 1.059, 폭 4 mm 1.016). 구(sphere)는 1.003이지만 타이어 옆으로 23.5 mm씩 튀어나와, 2 mm 얇은 원통으로 바꿈: 1.004(`183941`, 실효 0.288 m), 바닥 0.1 m/s 3 s 289 mm, 팔 움직일 때 2.5 mm. 카펫 측정(`2026-11-30_205520_drive`: 전진 470/505 mm, 회전 690/722°)은 헛돎이 커서 쓰지 않았다 | 2026-12-01 |
| 8 | 바닥 마찰, caster 저항 | 반영 없음 (`MATERIALS` 그대로) | 게임패드 바닥 주행 bag 12개(autobot 레포 `teleop/record.sh twin`, `~/.ros/autobot_bags/teleop_twin_20261202_*`, 약 44분)에서 `measure/scripts/floor_accel.py`: 바퀴 가속(odom 속도 미분) p50/p95/p99 0.018 / 0.11 / 0.24 m/s², 감속 0.017 / 0.13 / 0.34 m/s²(게임패드가 0.2–1.3 s 램프라 계단 입력 없음, 최고 0.26 m/s). IMU 전후 가속 대 바퀴 가속 기울기 1.02, 상관 0.81(n 10220) → 출발·정지에서 차체가 바퀴를 그대로 따라감(미끄러짐·정지 뒤 밀림 없음). `cmd_vel` → odom 지연 0.10–0.12 s로 띄운 바퀴(14)와 같음. 이 범위에서는 바닥 마찰이 결과를 바꾸지 않아 닫는다. 회전 끌림은 실물 `wheel_separation_multiplier` 1.12(7)가, 직진 5–6 % 과대는 반지름 쪽(미검증)이 맡는다. 1 m/s² 넘는 급출발·급정지는 재지 않았다 | 2026-12-03 |
| 12 | 전류 크기 | `exts/waffle.vopencr` 보정 없음 (`CURRENT_READ` 0.74 삭제) | sweep 위·아래 전류 반합이 URDF 중력의 joint2 0.73, joint3 0.69, joint4 0.55배. 팔 질량은 641 g(URDF 606 g)으로 맞고, 반합이 작은 것은 back-drive 쪽만 큰 마찰 때문이다(11). 방향별 마찰 sim은 보정 없이 반합 중력 joint3 0.337 / 0.323 (실물 0.342 / 0.306) | 2026-11-30 |
| 13 | 그리퍼 손가락 위치 | plugin·가상 OpenCR `GRIPPER_ZERO_M` -0.0033 (반영, `GRIPPER_M_PER_RAD` -0.015 그대로), URDF·SRDF 범위 -0.0063–0.0229 | 패드 안쪽 간격(캘리퍼), 이전 joint 0.025 / 0.020 / 0.015 / 0.010 / 0.005 / 0 / -0.003(닫힘 끝, 전류 한계)에서 63 / 53 / 43 / 33 / 24 / 18 / 15 mm. 0.010–0.025에서는 URDF 패드 간격 2 × (joint + 9.8 mm)보다 정확히 6.6 mm 좁아(기울기 같음) 손가락 하나당 -3.3 mm를 joint에 넣었다. 0.005 아래는 덜 좁아진다(닫힘 끝 15 mm). 처음 측정의 +17 mm는 조립 오류였다(재조립 후 사라짐). `run.py gripper` | 2026-11-30 |
| 14 | 바퀴 추종 (띄움, 전 속도) | 가상 OpenCR `WHEEL_I_STIFFNESS` 0.1 + 조건부 적분 `WHEEL_I_BAND` 0.3 rad/s (반영), plugin 바퀴 속도 상한·반올림 (반영) | `run.py wheel_full` + `wheel_full.py` (Pi bringup, `2026-11-30_224805`): cmd_vel stamp부터 반 속도 87–106 ms, 10–90 % 90–130 ms, overshoot 없음, 정지 반감 88–109 ms, 비율 0.95 (0.02 m/s)·0.97–0.98·0.96 (0.26 m/s), 사인 0.5/2 Hz gain 0.92/0.84, 30 s 드리프트 0.01 %. **1.80 rad/s 이상에서 바퀴가 멈췄다**: 바퀴 goal 331 단위 > 서보 Velocity Limit 330 → 서보가 거부(펌웨어는 337까지 허용). plugin이 두 바퀴를 같은 비율로 0.255 m/s 아래로 줄인다. sim(`--lift`, `225407`)은 지연 60–80 ms(PC bringup이라 짧음), overshoot I 0.05에서 1–8 %. **상자 위 parallel(2026-12-01)에서 sim 바퀴가 step 뒤 수 초 동안 1–2 % 빨랐다**: 가속 중 쌓인 위치 지연을 적분 항이 되찾는 windup(시상수 damping/I = 2 s), `wheel_full` 한 번에 회전 3.2° 차이. 지연이 0.3 rad/s 안일 때만 적분하도록 바꾸고 I를 0.1로 올림: sim 정속이 서보 goal 단위와 같고(overshoot 최대 1단위), 실물과 위치 기준 속도 차 0.3 % 이내, 바닥 0.1 m/s가 1.1 s에 goal 도달(이전 3 s 뒤 0.97), 팔 움직일 때 로봇 이동 2.5 mm | 2026-12-01 |
| 11 | 정지마찰 (joint1–4) | `exts/waffle.vopencr` `ARM_FRICTION_BACK` (0.75, 0.48), `ARM_FRICTION_LIFT` (0.4, 0.14) (2026-12-02 손목 D435 +81 g 뒤 재측정: 정지 lift 0.38–0.61·back 0.69–0.77, 미끄럼 lift 0.13–0.15, 케이블을 들어도 같음. sim stow 처짐 joint3 2.02° / 실물 2.06–2.28°. 상자 위 twin `arm --twin`(`2026-12-02_162644`)에서 stow 정지 sim−실물 joint3 +0.50 → +0.21°, joint2 −0.13 → +0.03°(12-01 대비). 이전 (0.85, 0.48), (0.17, 0.04)), `ARM_FRICTION_C` (0.015, 0.01) (반영: PhysX joint friction은 drive에 맞서서 못 쓰고, 가상 OpenCR이 effort로 넣는다. `reports/2026-11-30 arm gear friction.md`) | sweep 자세 / stow 반차: joint1 0.022 / 0.014, joint2 0.248 / 0.051, joint3 0.249 / 0.239, joint4 0.029 / 0.043 N·m. URDF 중력으로 방향을 나누면 back-drive 0.75–1.0 × \|중력 torque\|, 들어 올리는 방향 0.07–0.53 (joint4는 음수였다: URDF link5 무게중심을 (0.055, 0, 0.007) → (0.024, 0, 0.009) m로 옮김). sim 방향별 모델: 반차 joint2 0.225 / 0.042, joint3 0.232 / 0.224 | 2026-11-30 |
| 15 | 관절 강성, 부하 감도 (추) | 반영 없음 (sim `ARM_STIFFNESS` 18.9, `KT` 1.78 그대로) | `run.py weight` + `weight.py` (`2026-12-01_165910_weight`, 91 g을 손목 `link5`에, 앞팔 수평 자세에서 아래·위에서 접근해 3번씩): joint3 lift 강성 19.4 N·m/rad, 전류당 토크 1.79 N·m/A로 datasheet와 같다(servo가 spec보다 세다는 가설 기각). 추 없이 천천히 접근한 정지 오차는 sim과 같다 (lift joint2 −1.97 / sim −1.93°, joint3 −1.50 / −1.49°; back은 sim이 0.17° 더 처짐). 추에 대한 처짐 증가는 joint2 lift만 다르다: 실물 0.62° / sim 0.42°(91 g당, joint2 들어 올리는 방향 마찰이 부하의 약 0.5배, sim 공통 0.04). 그리퍼 끝으로 약 1 mm라 관절별 계수는 넣지 않았다. 전류 변화는 오차 변화와 같은 정보다(P 제어, 0.183 A/°) | 2026-12-01 |
| 16 | 카메라 장착 위치 (extrinsics) | 반영 없음 (`model/waffle.urdf` 그대로) | Pi camera: 렌즈 중심 높이 자 실측 103 mm = URDF. 손목 D435: `measure/scripts/camera_extrinsics.py` (보드 고정, Pi camera URDF 위치를 기준으로 보드를 놓고 팔 12자세의 D435 영상에서 link5 기준 위치 계산) URDF 대비 xyz +6.1 / +2.3 / −1.3 mm, rpy −0.7 / +0.2 / +0.4°, 자세 간 표준편차 4–7 mm·0.5–0.7°(관절 이격·처짐) → URDF(브래킷 CAD)가 약 6 mm·1° 안에서 맞음. 기준 없는 hand-eye(OpenCV 5가지)는 손목 roll이 없고 그리퍼가 화면 가운데를 가려 자세 범위가 좁아(23×14×1°) 1–6 cm씩 엇갈려 쓰지 않음 | 2026-12-03 |
| 17 | Backlash, 접근 방향 이력 | 반영 없음 (가상 OpenCR 마찰 모델이 이미 재현) | `measure/scripts/arm_backlash.py`: 앞으로 뻗은 자세에서 관절마다 ±0.06 rad 아래·위에서 같은 목표로 3회씩, `/joint_states`와 Pi camera 속 그리퍼 테이프 위치를 비교. 아래−위 각도 차(엔코더): joint1 −0.18, joint2 −2.72, joint3 −1.14, joint4 −0.26°. 영상 차에서 엔코더 차를 뺀 숨은 유격(혼·브래킷·링크): −0.05 / −0.13 / +0.05 / 0.00° → 이력은 거의 다 서보 위치 오차(정지마찰·중력)이고 엔코더 뒤 유격은 0.1° 수준. sim 같은 시험(엔코더만): 0.00 / −3.43 / −1.14 / −0.44° → joint3은 같고 joint2는 sim이 0.7° 크며 joint1은 sim에 이력 없음 | 2026-12-03 |
| 18 | D435 depth noise | `sim/build_robot.py` `DEPTH_NOISE` subpixel 0.08 → 0.106 px (k 0.0042 → 0.0055 /m, 반영) | `measure/scripts/depth_plane.py`: 팔 LOOK(카메라 수평, 0.35 m), 흰 무광 판·벽 0.23–1.01 m 7곳, 거리는 LiDAR, ROI는 그리퍼 위 띠, 60 frame. frame 간 std(temporal) 0.13 / 0.46 / 1.77 / 3.39 / 5.06 / 6.31 mm at 0.23 / 0.35 / 0.63 / 0.83 / 0.94 / 1.01 m → $\sigma = k z^2$ fit(z > 0.3) 0.0055, 지수까지 0.0056 $z^{2.46}$. fill 99.7–100 %(무광 면, emitter 켬: hole 모델 불필요, 검은·광택 면 미측정). 60 frame 평균도 평면에서 1.6–3.8 mm RMS 벗어남(고정 굴곡, sim 없음, 미반영). depth가 LiDAR 거리보다 약 13 mm 짧음: sim 같은 측정(`--sim-time --targets`, 벽 scene)은 −0.6 ~ +0.6 mm라 실물 쪽 원인: D435가 URDF보다 앞뒤 +5.9 mm(16번 extrinsic), LiDAR가 +6 mm 길게 읽음(줄자 벽 → LiDAR 중심 705 mm에서 `/scan` 711.3 mm, 11-30 360 → 365 mm), 합 약 −12 mm. LiDAR 위치는 URDF대로(패널 중심 앞 약 40 / 42.8 mm). 비스듬한 면: 책상 면(`depth_plane.py --floor`)에서 depth 평면이 FK보다 2.5–4.0° 덜 기울고(높이 차 +1–5 mm), 세운 보드(`board_tilt.py`)에서 depth가 컬러 PnP보다 0.8–1.8° 같은 방향 → 대부분 depth의 각도 오차, URDF pitch는 그대로(컬러로 본 보드 기울기는 자세 간 0.9° 안). sim 렌더 depth k 0.0054로 반영 확인(0.49–1.19 m; 0.35 m 이하는 sim `/scan`이 0이라 못 잼). `reports/2026-12-05 depth noise.md` | 2026-12-05 |
| 19 | 그리퍼 열고 닫는 속도 | 반영 없음 (sim 가상 OpenCR의 XM430 profile이 이미 재현) | `run.py gripper_speed` + `measure/scripts/gripper_speed.py` (`2026-12-05_155450_gripper_speed`, 빈 손 끝까지 열기·닫기를 0.1 s 명령으로 3회 왕복): 손가락 하나 평균 40.0 / 최고 57–61 mm/s, 10–90 % 580 ms. profile acceleration 20(손가락 112 mm/s²)이 속도를 정한다: 29 mm는 profile velocity 200(72 mm/s)에 닿기 전에 감속하는 삼각 profile이라 이론 최고 57 mm/s, 10–90 % 562 ms. sim(headless, 가상 OpenCR PTY): 평균 43.0 / 최고 56 mm/s, 10–90 % 502 ms로 맞음. 명령부터 10 %까지 실물 약 390 ms(Wi-Fi·action 포함), sim 225 ms(board 쓰기부터). 닫힘 끝: 실물은 joint −6.1 mm까지 닫히고 전류 0.128 A(48 단위, 한계 아래). sim은 손가락 mesh 충돌 형상의 뿌리끼리 먼저 닿아 +0.7 mm(패드 간격 약 21 mm, 실물 15 mm)에서 전류 한계 80으로 막혔다(상자 충돌 형상 때는 −4.0 mm) → `sim/build_robot.py` `finger_hulls()`에서 좌우 손가락 충돌을 뺐다(`FilteredPairsAPI`). 이제 sim은 관절 한계 −6.3 mm까지 닫히고 전류 2(실물은 끝에서 48로 무언가를 누름, 미재현). 30 mm 큐브 `grasp.py`는 그대로 잡는다(손가락 5.6 mm, 38 mm 들어 5초 유지) | 2026-12-05 |

IMU 가속도 offset (sim은 보정 후 남는 2.5 mg를 bias로 둔다, `IMU_NOISE`): 펌웨어는 gyro만 보정한다. 정지 |acc|가 10.44 m/s²였고, 같은 자리에서 180° 돌려 읽은 두 값의 평균이 센서 offset (0.157, -0.086, z 0.633) m/s², 차이의 절반이 책상 기울기(0.05°)다. 이 값을 펌웨어에서 뺀다(`firmware/flash.sh`의 `IMU_ACC_BIAS`, ADC count 262 -144 1058). 보정 후 (-0.004, -0.023, 9.803) m/s², roll/pitch -0.14°/0.02° (이전 -0.42°/-0.90°). z가 offset인지 scale 오차인지는 뒤집어 재야 가린다. gyro는 펌웨어가 3 LSB(0.18°/s) 이하를 0으로 자른다.

그 밖에 잰 것: 빠르게 들어 올린 step·raw step 뒤 정지 위치는 실물 6번(2026-12-01) 표준편차 0.00–0.06°로 재현된다(관성으로 더 올라간 뒤 기어 정지마찰에 걸림). sim은 그 지점보다 약 0.5° 낮게 멈춘다(그리퍼 끝 약 2 mm). 천천히 접근하면 맞으므로(15) 맞추지 않고 둔다. 그 밖에 잰 것: stow 정지 오차 joint3 +0.4–1.1°. 빠른 step(0.3 rad/0.1 s)은 몸체를 흔들어 0.5 s로 바꿨고, profile을 끈 raw joint2는 몸체에 최대 7.8 m/s² 순간 충격을 준다(backlash로 추정).

## 한 번에 재기 (1, 3–6, 11)

`scripts/run.py`가 rosbag을 녹화하면서 팔이나 바퀴를 정해진 순서로 움직인다. 팔과 바퀴는 따로 돌린다.

팔 (약 5분, 끝나면 stow). 팔 주변을 비운다:

```bash
python3 measure/scripts/run.py arm
```

바퀴 (약 20초). 바퀴를 바닥에서 띄운다:

```bash
python3 measure/scripts/run.py wheel
```

| 구간 | 동작 | 나오는 값 |
| --- | --- | --- |
| still | arm: stow로 10초 정지, wheel: 5초 정지 | stow 정지 오차·유지 전류(arm), IMU bias·noise, `/joint_states` 주기 |
| step | 관절마다 0.3 rad를 0.5초에 갔다 온다 | 명령부터 움직임까지 지연, overshoot, 2 % 정착 시간 (4, 6) |
| raw | 관절마다 서보 profile을 끄고 0.1 rad step을 갔다 온다 | 서보 자체의 응답: damping·armature를 맞출 기준 (6) |
| sweep | 관절마다 0.2·0.5 rad/s로 두 번 왕복 | Coulomb·viscous 마찰 (3), bus 주기 (5) |
| wheel | `cmd_vel` 0.1 m/s, 0.5 rad/s step (wheel) | 바퀴 지연, 명령 대비 속도 비 |
| creep | 관절마다 sweep 자세와 stow에서 정지 상태로부터 0.01 rad/s로 위·아래 0.03 rad씩 두 번 (stiction) | 움직이기 시작하는 전류: 정지마찰 (11) |
| move | 속도 세 쌍(0.05·0.1·0.2 m/s, 0.3·0.5·1.0 rad/s)마다 0.15·0.04 m 전후진, 0.35·0.12 rad 양방향 회전. odom이 목표에 닿으면 0을 보내고 1.5초 뒤 odom을 읽는다 (drive) | 정지 명령 뒤 더 가는 거리와 회전 비대칭 (odom 기준) |
| tape | 0.1 m/s로 0.5 m 직진 후 줄자로 잰 거리(mm) 입력 (drive) | 바퀴 반지름 (7) |
| spin | 0.5 rad/s로 제자리 두 바퀴 후 출발 방향 표시에서 벗어난 각도(°) 입력 (drive) | 바퀴 간격 (7) |

정지마찰 (약 4분, 끝나면 stow). 팔 주변을 비운다:

```bash
python3 measure/scripts/run.py stiction
```

주행 (약 3분, 팔은 stow 그대로). 바닥에 놓고 앞뒤로 0.6 m씩 비운다. tape와 spin에서 멈추고 바닥 표시를 기다린다. 줄자 값과 각도를 입력하고, Enter만 누르면 건너뛴다. move의 오차는 odom 기준이라 바퀴 반지름·간격 오차는 tape와 spin에서만 드러난다:

```bash
python3 measure/scripts/run.py drive
```

입력을 받으므로 터미널에서 직접 실행한다(터미널이 아니면 tape·spin 입력을 건너뛴다). tape와 spin만 다시 하려면 `--tape-only`를 붙인다.

카메라 `camera_info`도 같이 녹화해 intrinsic과 image–joint stamp 차이(4)를 낸다. 영상은 크기 때문에 녹화하지 않는다.

Isaac 가상 봇에서 잴 때는 `--sim-time`을 붙인다(`ROS_DOMAIN_ID`는 bringup과 같게). 실물과 비교한 결과는 `reports/`에 둔다. `mode:=virtual`은 Isaac의 물리 시간(`/clock`)으로 돌기 때문에, run.py의 구간·대기·bag도 같은 시간을 써야 한다. 이렇게 하면 Isaac이 GUI나 카메라 때문에 실시간보다 느려도 결과가 같다. `--no-camera`는 `camera_info`를 빼고 녹화한다.

결과는 화면에 출력되고 그 run 폴더의 `summary.json`에 남는다.

```bash
python3 measure/scripts/analyze.py measure/bags/<yyyy-mm-dd_HHMMSS>_<arm|wheel|stiction>
```

- 정지마찰: 같은 각도에서 정지 상태로부터 위·아래로 움직이기 시작할 때 전류(2 tick 움직이기 전까지의 최대값)의 차이 절반이다. 합의 절반은 그 자세의 중력 torque다.
- 마찰: 같은 각도에서 두 방향 전류의 차이 절반이 마찰이다(중력이 지워진다). 두 속도에서 $F = \tau_c + b\,\omega$를 푼다. $K_t$ = 1.78 N·m/A는 근사다.
- raw: profile 없이 서보 자체의 응답이다(peak 시각, overshoot, 정착 시간). 같은 run을 Isaac 가상 봇에 돌려 `ARM_DAMPING`·`ARM_ARMATURE`를 이 지표에 맞춘다. 전류로 $K$, $D$, $J$를 직접 푸는 fit은 실측에서 맞지 않아 뺐다(전류가 움직임보다 30–60 ms 먼저 튀고, 가속 중에는 0 근처).
- bus 주기: sweep 중 위치 값이 바뀌는 간격의 중앙값이다. `/joint_states` 주기와 같게 나오면 board가 controller 주기보다 늦지 않다는 뜻까지만 안다.
- `link`: 녹화 구간 안 `/rosout`의 controller_manager `Overrun detected` 수(100 Hz 주기를 놓친 횟수)와 plugin의 `in a row` WARN 수(OpenCR read 실패).
- 지연: `delay`는 명령 시각(run.py 컴퓨터)부터 관절이 2 tick 움직일 때까지, `robot`은 controller reference가 2 tick 움직인 시각부터라 로봇 시계만 쓴다. bringup을 Pi에서 돌리면 `robot`을 본다. 바퀴 지연은 `cmd_vel` header stamp부터다.
- `peak`는 overshoot가 없으면 빠지고, 구간 끝 0.25 s 안까지 band 밖이면 `not settled`다. 정지 gyro가 대부분 0인 것은 펌웨어 deadband라 noise가 아니다.
- 구간 시각은 run.py를 돌린 컴퓨터의 시계다(`--sim-time`이면 `/clock`). bringup을 다른 컴퓨터(Pi)에서 돌리면 시계 차이만큼 구간이 어긋난다(Pi는 10 ms 안으로 맞았다).

## 제자리 회전 (7)

딱딱한 바닥에서 로봇 왼쪽(20–160°) 1 m 안에 상자를 두고, 둘레 0.3 m를 비운다. odom으로 2바퀴씩 양방향 2번 돈다(약 4분, 시작할 때 Enter):

```bash
python3 measure/scripts/run.py spin
```

```bash
python3 measure/scripts/spin.py measure/bags/<시각>_spin
```

- 실제 회전 = 정수 바퀴 + 멈춘 전후 상자 면 방향 차이. 면 방향은 로봇이 조금 밀려도 변하지 않는다. 상자 모서리가 보이면 면을 나눠 쓰고, 회전 뒤에는 gyro가 가리키는 면을 고른다. gyro와 15° 넘게 다르면 뺀다.
- 실효 간격 = odom `wheel_separation`(실행 때 읽어 segments.json에 남김) × odom / 실제.

## 추로 재기 (15)

앞팔을 수평으로 뻗은 자세에서 추 없이 · 달고 각 관절의 정지 오차를 잰다. 자세로 간 뒤 추 무게(g)를 묻고, 추를 걸고 뺄 때 Enter를 기다린다(터미널에서 돌린다). 팔 주변을 비운다:

```bash
python3 measure/scripts/run.py weight
```

```bash
python3 measure/scripts/weight.py measure/bags/<시각>_weight [link5]
```

- 추는 무거울수록 정확하다(91 g: joint2 오차 변화 0.4–0.6°, servo 분해능 0.088°). `link5`는 손목(joint4 축)에 단 경우, 생략하면 그리퍼 끝이다.
- lift(아래에서 들어 올려 멈춤) 결과로 강성을 본다. back은 마찰이 추 무게까지 받쳐 강성이 부풀려진다.

## 줄자로 재기 (7, 8)

7. 바퀴: 직진 1 m와 제자리 360° 회전에서 `/odom`과 줄자 값을 비교한다. track 폭은 두 바퀴 중심 사이를 직접 잰다.
8. 바닥: 같은 `cmd_vel`에서 실물과 가상 봇의 이동 거리를 비교한다.
