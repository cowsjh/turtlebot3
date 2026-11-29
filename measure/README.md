# 실측

실물 로봇에서 잰 값을 모으는 곳이다. 잰 값은 아래 표의 "반영 위치"에 넣고, 이 표에 값과 날짜를 남긴다.

- 원시 데이터(rosbag)는 `measure/bags/`에 둔다. git에 올리지 않는다(`.gitignore`).
- bringup은 실물 기본값이다. OpenCR은 노트북 USB에 바로 꽂고 12 V를 켠 뒤 RESET을 누른다. 펌웨어는 부팅할 때만 서보를 찾고, USB나 12 V 하나만 뺐다 꽂아서는 다시 부팅하지 않는다.

```bash
ros2 launch turtlebot_bringup robot.launch.py
```

## 항목

| # | 항목 | 반영 위치 | 값 | 날짜 |
| --- | --- | --- | --- | --- |
| 1 | 카메라 intrinsic (fx, fy, cx, cy) | `sim/build_robot.py` `CAMERAS` (반영) | 606.29, 605.92, 323.38, 240.73 (640×480, distortion 0) | 2026-11-29 |
| 3 | Gear friction (joint1–4 Coulomb, viscous) | `sim/build_robot.py` `ARM_FRICTION` (반영) | Coulomb joint2 0.104, joint3 0.119 N·m. joint1·4는 분해능(약 0.002 N·m) 아래. viscous는 음수로 나와 0 | 2026-11-29 |
| 4 | 명령–반응 지연, image–joint stamp 차이 | 가상 OpenCR 지연, 카메라 publish 시각 (미반영: 설정 없음) | 팔 step 지연 실물 66–121 ms, 가상 22–30 ms. 바퀴(띄움) 107–154 ms. camera image가 joint보다 35 ms 늦게 도착 | 2026-11-29 |
| 5 | 서보 bus 주기 | 가상 OpenCR 주기 | 펌웨어 패치 후 10 ms (read 주기와 같음, 더 세밀하게는 못 잼). USB 왕복 1회 약 2 ms | 2026-11-29 |
| 6 | Armature 검증 (step overshoot, 정착 시간) | `ARM_ARMATURE`, `ARM_DAMPING` (미반영: Isaac에서 raw 지표 맞추기 필요) | stiffness 약 20 N·m/rad (sim 18.9와 일치). raw step peak 시각 joint1 0.38–0.62, joint2 0.22–0.24, joint3 0.19–0.22, joint4 0.25–0.33 s, overshoot 7.6·10–14·0.6–1.4·0–1.6 % | 2026-11-29 |
| 7 | 바퀴 반지름, track 폭 | `model/turtlebot.urdf`, `controllers.yaml` | | |
| 8 | 바닥 마찰, caster 저항 | `MATERIALS` | | |

그 밖에 잰 것: 정지 IMU |acc| 10.43–10.49 m/s² (9.81보다 약 6.5 % 큼, sim 미반영), stow 정지 오차 joint3 +0.4–1.1°. 빠른 step(0.3 rad/0.1 s)은 몸체를 흔들어 0.5 s로 바꿨고, profile을 끈 raw joint2는 몸체에 최대 7.8 m/s² 순간 충격을 준다(backlash로 추정).

## 한 번에 재기 (1, 3–6)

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

카메라 `camera_info`도 같이 녹화해 intrinsic과 image–joint stamp 차이(4)를 낸다. 영상은 크기 때문에 녹화하지 않는다.

결과는 화면에 출력되고 그 run 폴더의 `summary.json`에 남는다.

```bash
python3 measure/scripts/analyze.py measure/bags/<yyyy-mm-dd_HHMMSS>_<arm|wheel>
```

- 마찰: 같은 각도에서 두 방향 전류의 차이 절반이 마찰이다(중력이 지워진다). 두 속도에서 $F = \tau_c + b\,\omega$를 푼다. $K_t$ = 1.78 N·m/A는 근사다.
- raw: profile 없이 서보 자체의 응답이다(peak 시각, overshoot, 정착 시간). 같은 run을 Isaac 가상 봇에 돌려 `ARM_DAMPING`·`ARM_ARMATURE`를 이 지표에 맞춘다. 전류로 $K$, $D$, $J$를 직접 푸는 fit은 실측에서 맞지 않아 뺐다(전류가 움직임보다 30–60 ms 먼저 튀고, 가속 중에는 0 근처).
- bus 주기: sweep 중 위치 값이 바뀌는 간격의 중앙값이다. `/joint_states` 주기와 같게 나오면 board가 controller 주기보다 늦지 않다는 뜻까지만 안다.
- `link`: `/rosout`의 `in a row` WARN 수다. 실물 USB에서 read가 얼마나 자주 실패하는지 보여 준다.
- 구간 시각은 run.py를 돌린 컴퓨터의 시계다. bringup을 다른 컴퓨터(Pi)에서 돌리면 시계 차이만큼 구간이 어긋난다.

## 줄자로 재기 (7, 8)

7. 바퀴: 직진 1 m와 제자리 360° 회전에서 `/odom`과 줄자 값을 비교한다. track 폭은 두 바퀴 중심 사이를 직접 잰다.
8. 바닥: 같은 `cmd_vel`에서 실물과 가상 봇의 이동 거리를 비교한다.
