## 요약

> 최종 sim(S5)은 실물과 raw step 응답이 거의 같다. joint2 peak 0.225 s(실물 0.224 s), joint3 정착 0.19 s(실물 0.16 s), bus 주기 10 ms(실물 10.7 ms)다. 이전 sim이 실물보다 두 배 느렸던 원인은 물리값이 아니라 Isaac이 실제 시간의 약 0.5배로 돌던 것이었다. 남은 차이는 두 가지다. stow 처짐 joint3 +1.40°(실물 +0.43°)와 joint1 raw overshoot 0 %(실물 7.9 %)다.
> 그 뒤 로봇 쪽 전체를 sim 시간(`/clock`)으로 돌리게 바꿨다. GUI에서 카메라를 켠 채(실시간의 0.35–0.46배)로 돌려도(S7) 결과가 실시간 headless(S5)와 같다(peak 0.197 s, bus 10 ms).

## 설정

- 질문: Isaac 가상 봇이 실물 팔의 응답(지연, overshoot, 정착, 처짐)과 서보 전류를 얼마나 재현하는가. 원인을 하나씩 고치면 어떻게 바뀌는가.
- 환경: Ubuntu 24.04, ROS 2 Lyrical, Isaac Sim 6.2.0 (headless), RTX 5060 Laptop GPU 8 GB. 실물은 TurtleBot3 Waffle Pi + OpenMANIPULATOR-X, OpenCR 펌웨어 100 Hz 패치.
- 측정: `measure/scripts/run.py arm`(still → step → raw → sweep)을 실물과 sim에 같게 돌렸다. sim은 `ros2 launch turtlebot_bringup robot.launch.py mode:=virtual`과 `sim/run_isaac.py --headless`로 돌렸다. raw step은 서보 profile을 끄고 0.1 rad를 관절마다 두 번(나가고 돌아오기) 움직인 것이다. 관절 4개 × 2번이라 run마다 8개다.
- 실물 기준 run은 `2026-11-29_154634_arm`(OpenCR을 PC에 직결)이다. 비교용으로 `165340_arm`(bringup을 Pi에서 실행)도 넣었다.
- sim은 S1 → S5 순서로 하나씩 고친 run이다.

| run | bag | 바뀐 것 |
| --- | --- | --- |
| S1 | `171844_arm` | 물리 120 Hz, 앱 갱신 한 번에 물리 step 한 번, 마찰 0.104/0.119 N·m, damping 0.90, armature 0.0135 |
| S2 | `173452_arm` | + 정지마찰 0.29/0.36, 동마찰 0.15/0.17 (stiction 실측 반영) |
| S3 | `181307_arm` | 마찰 없음, damping 1.04, armature 0.0055 (마찰 없는 모델로 다시 맞춤) |
| S4 | `183304_arm` | + headless에서 뷰포트 렌더링 끔(실시간), 측정 중 카메라 구독 안 함 |
| S5 | `184529_arm` | + 가상 OpenCR의 팔 관절 속도를 위치 변화량으로 계산 |
| S6 | `203119_arm` | + sim 시간: 물리 200 Hz, 앱 갱신마다 10 ms, `/clock`, 펌웨어와 bringup이 sim 시간으로 돎. headless, 카메라 켬 (실시간의 0.57–0.89배) |
| S7 | `205210_arm` | S6을 GUI로, 카메라 켬 (실시간의 0.35–0.46배) |

- 정지마찰 측정은 실물 `172623_stiction`, sim(S2 설정) `173947_stiction`이다.
- 마찰 단독 시험(probe)은 ROS 없이 Isaac에서 팔만 띄우고 마찰 세 가지(없음 / static = dynamic 0.15·0.17 / 측정값 0.29·0.36)를 비교했다. stow에서 10초 유지하며 joint3 위치를 1초마다 기록했다.

## 결과

| run | bus 주기 (ms) | stow joint3 (°) | raw peak joint2 (s) | raw overshoot j1 / j2 / j3 / j4 (%) | raw 정착 j3 / j4 (s) | 지연 raw / step, 로봇 쪽 (ms) |
| --- | --- | --- | --- | --- | --- | --- |
| 실물 (PC 직결) | 10.7 | +0.43 | 0.224 | 7.9 / 11.2 / 1.0 / 1.2 | 0.16 / 0.17 | 14 / 55 |
| 실물 (Pi) | 11.0 | +0.43 | 0.233 | 9.5 / 12.0 / 0.9 / 0.6 | 0.18 / 0.17 | 17 / 68 |
| S1 | 20.0 | +1.84 | 0.420 | 3.1 / 5.7 / 2.8 / 0.0 | 0.79 / 0.30 | 41 / 105 |
| S2 | 20.0 | +2.23 | 0.440 | 3.1 / 2.6 / 0.8 / 0.0 | 0.55 / 0.30 | 49 / 106 |
| S3 | 20.0 | +1.40 | 0.426 | 0.0 / 6.6 / 0.0 / 0.0 | 0.35 / 0.45 | 43 / 93 |
| S4 | 10.0 | +1.40 | 0.201 | 0.0 / 6.6 / 0.0 / 0.0 | 0.17 / 0.21 | 15 / 46 |
| S5 | 10.0 | +1.40 | 0.225 | 0.0 / 6.6 / 0.0 / 0.0 | 0.19 / 0.24 | 25 / 57 |
| S6 | 10.0 | +1.40 | 0.200 | 0.0 / 5.8 / 0.0 / 0.0 | 0.17 / 0.22 | 17 / 51 |
| S7 | 10.0 | +1.40 | 0.197 | 0.0 / 5.8 / 0.0 / 0.0 | 0.16 / 0.22 | 19 / 52 |

값은 모두 run 하나에서 나온 것이다. overshoot, 정착, peak는 관절마다 두 step의 평균이고, 지연은 raw 8개와 step 8개의 평균이다.

![raw step: 실물 vs sim 단계별](2026-11-29%20sim%20raw%20step%20vs%20real.png)

joint3 stow 처짐 (실물, 마찰 probe, sim 단계별). 빨간 점선은 마찰 없이 중력 ÷ stiffness로 계산한 값(1.42°)이다. probe measured의 막대는 10초 유지 중 흔들린 범위다.

![joint3 stow 처짐](2026-11-29%20joint3%20stow%20sag.png)

| 정지마찰 (N·m) | joint2 sweep / stow | joint3 sweep / stow | joint1, joint4 |
| --- | --- | --- | --- |
| 실물 | 0.248 / 0.051 | 0.249 / 0.239 | 0.014–0.043 |
| sim S2 (설정 0.29 / 0.36) | 0.203 / 0.277 | 0.198 / 0.228 | 0.014–0.015 |

가상 OpenCR이 보고한 joint3 stow 전류 × Kt와 stiffness × 처짐을 비교했다. 두 값이 같아야 전류가 맞는 것이다.

![가상 OpenCR 전류 확인](2026-11-29%20virtual%20current%20check.png)

## 문제

1. **S1–S3의 sim 응답이 실물의 두 배 느리다.** raw peak joint2가 0.42–0.44 s(실물 0.224 s)이고, 로봇 쪽 지연은 41–49 ms(실물 14 ms)다. bus 주기는 20 ms(실물 10.7 ms)다.
2. **정지마찰을 넣으니 처짐이 오히려 커진다.** joint3 처짐이 S1(마찰 0.119) 1.84°, S2(정지 0.36) 2.23°다. 마찰을 뺀 S3는 1.40°다. probe에서도 같은 경향이고(1.435° → 1.967° → 2.521°), 정지마찰 > 동마찰이면 유지 중 1.92–2.54°에서 흔들린다. sim에서 잰 정지마찰도 설정값보다 작다(joint3 0.198–0.228, 설정 0.36).
3. **가상 OpenCR 전류가 25 % 작게 나온다.** S3와 S4에서 joint3 stow 보고 전류는 0.345 N·m인데, stiffness × 처짐은 0.463 N·m다. bag의 `joint_states` 속도도 멈춘 상태에서 joint3 -0.12, joint2 0.048, joint4 -0.024 rad/s다. 실물은 0이다.
4. **stow 처짐이 실물보다 0.97° 크다** (S5 +1.40°, 실물 +0.43°). 그리퍼 끝에서 약 4 mm다.
5. **joint1 raw overshoot가 없다** (S5 0 %, 실물 7.9 %). joint2는 6.6 %로 실물 11.2 %의 약 0.6배다.

fairness:
- 조건별 run이 하나씩이라(관절마다 raw step 2개) 차이는 "경향"으로만 읽는다.
- S4와 S5의 로봇 쪽 지연 차이(15 → 25 ms)는 10 ms 분해능과 run 사이 편차 수준이다.
- 실물 PC 직결 run은 IMU 보정 펌웨어 이전 것이라 IMU 값은 비교에서 뺐다.

## 원인

1. **확인: Isaac이 실제 시간의 0.5배로 돌았다.**
   - `run_isaac.py`에 넣은 real-time factor 로그가 0.44–0.55다. 카메라 구독이 없어도 그렇다.
   - headless에서도 뷰포트가 앱 갱신(120 Hz)마다 렌더링해서 갱신 한 번이 약 17 ms 걸렸다.
   - 가상 OpenCR 펌웨어는 실제 시계로 10 ms마다 서보를 읽으므로, sim 상태가 20 ms마다 바뀌고 물리 응답이 두 배 늘어 보였다.
   - 뷰포트를 끈 S4는 0.98이다. 카메라를 구독하면 0.56–0.72로 다시 떨어진다(8 GB GPU).
2. **확인 (probe): PhysX 관절 마찰은 움직임이 아니라 drive에 맞선다.**
   - joint3에 static = dynamic 0.17을 넣었더니, 위로 밀든 아래로 밀든 0.35 s(마찰 없을 때와 같은 시점)에 바로 움직였다.
   - 대신 멈춰 있을 때 drive가 버티는 torque가 0.40 → 0.60 N·m로 커졌다. 처짐이 (중력 + 마찰) ÷ stiffness만큼 는다.
   - 중력을 받는 관절은 drive가 늘 위로 밀기 때문에, 마찰이 늘 아래로 걸린다. 실물 기어처럼 버티는 마찰은 PhysX 관절 마찰로 만들 수 없다.
   - PhysX 문서(Context7)에는 정지마찰이 "움직이기 시작하는 effort"라고만 되어 있다. 이 동작은 문서가 아니라 probe로 확인한 것이다.
3. **확인: PhysX가 중력을 받는 정지 관절에 0이 아닌 속도를 보고한다.**
   - joint3 stow에서 위치는 바뀌지 않는데(1.25546 rad 고정) `get_dof_velocities`가 -0.126 rad/s를 준다.
   - 가상 OpenCR은 전류를 kp(target − q) − kd·qd로 계산하므로, kd·qd = 1.04 × 0.126 = 0.131 N·m만큼 작아졌다.
   - drive gain은 kp 18.9, kd 1.04로 바르게 읽혔다. PhysX가 직접 보고한 관절 힘(-0.471 N·m)은 stiffness × 처짐과 맞는다. 그러니 실제 물리는 정상이고, 보고되는 속도 값만 틀리다.
4. **확인: 실물에서는 기어 정지마찰이 중력의 일부를 받친다.**
   - 실물 정지마찰은 joint3에서 하중의 약 0.78배다(0.239 N·m, 같은 전류 기준 중력 0.306 N·m).
   - 실물 stow에서는 보고 전류 × Kt(0.143 N·m)가 stiffness × 처짐(0.143 N·m)과 같다. 실물 서보가 내는 힘은 0.143 N·m뿐이고, 중력의 나머지는 마찰이 받친다.
   - sim에는 이 마찰이 없으니 중력을 전부 drive가 받쳐서 1.40°가 된다(원인 2 때문에 PhysX 마찰로는 대신할 수 없다).
5. **가설: damping 하나를 네 관절에 같이 쓴다.**
   - damping 1.04 / armature 0.0055는 raw step 16개를 관절 공통값으로 맞춘 것이다.
   - joint1은 중력이 없고 관성이 작아 실물에서 감쇠가 약하다.
   - 검증: 관절별로 damping을 맞춰 joint1·joint2 overshoot를 비교한다.

## 해결 방법

1. **(적용, 검증) headless에서 뷰포트 렌더링을 끄고 측정 중에는 카메라를 뺐다.**
   - `run_isaac.py`의 `SimulationApp`에 `disable_viewport_updates`를 주고, `run.py`에 `--no-camera`를 추가했다.
   - S3 → S4에서 real-time factor 0.5 → 0.98, bus 주기 20 → 10 ms, raw peak joint2 0.426 → 0.201 s(실물 0.224), 로봇 쪽 raw 지연 43 → 15 ms(실물 14)로 바뀌었다.
   - 카메라를 켜고도 실시간을 유지하려면 렌더링과 물리 step을 떼어 놓아야 한다. publish할 때만 카메라를 렌더링하게 해 봤지만 GPU 메모리가 부족해(OUT_OF_DEVICE_MEMORY) 되돌렸다.
   - **(적용, 검증) 이후 로봇 쪽 전체를 sim 시간으로 돌리게 바꿔서 실시간 여부와 상관이 없어졌다.**
     - Isaac 물리를 200 Hz로 올리고 앱 갱신마다 10 ms씩 진행한다. `turtlebot.sensors`가 물리 step마다 `/clock`을 publish한다.
     - 가상 OpenCR 펌웨어 시계(millis, 서보 profile)가 물리 시간을 따른다.
     - `mode:=virtual` bringup과 MoveIt은 `use_sim_time`으로 돈다. controller_manager도 sim 시간 기준 100 Hz다(ros2_control 문서, Context7). `run.py`에는 `--sim-time`을 추가했다.
     - 실행 속도가 실시간의 0.35–0.46배인 GUI(S7)와 0.57–0.89배인 headless(S6)에서, 카메라를 켠 채로도 결과가 같다. raw peak joint2는 0.197 / 0.200 s, 로봇 쪽 지연은 19 / 17 ms, bus 주기는 10 ms다.
     - 하드웨어 plugin은 부팅과 IMU 보정 응답을 최대 15초 기다린다. 가상 보드가 이 둘을 sim 시간으로 하기 때문이다.
2. **(적용) 팔 관절 마찰을 0으로 두었다.**
   - 처짐이 S2 2.23° → S3 1.40°로, 마찰 없는 계산값과 같아졌다. 실측 마찰값은 `measure/README.md` 3번·11번 항목에 남겼다.
   - 마찰을 뺀 모델로 damping 0.90 → 1.04, armature 0.0135 → 0.0055를 다시 맞췄다. 실물 raw step 16개 기준 위치 rms가 0.13–0.50° → 0.10–0.42°로 줄었다.
3. **(적용, 검증) 가상 OpenCR이 팔 관절 속도를 위치 변화량 ÷ dt로 계산한다.**
   - S4 → S5에서 joint3 보고 전류가 0.345 → 0.474 N·m로 바뀌어 stiffness × 처짐(0.463)과 맞는다.
   - `/joint_states`의 정지 속도도 실물처럼 0이 된다.
4. **(미적용) 처짐 차이 0.97°(약 4 mm)는 그대로 둔다.**
   - 넣을 수 있는 방법은 가상 OpenCR이 매 step 중력 torque의 일부(α ≈ 0.4)를 관절에 더해 실물 기어가 받치는 몫을 흉내 내는 것이다.
   - VLA를 실물에 옮겼을 때 mm 단위 오차가 문제로 보이면 넣는다.
5. **(다음) 관절별 damping 맞추기.**
   - joint1 overshoot 0 % vs 실물 7.9 %를 줄이는 것이 목표다.

## 재현

- 데이터: `measure/bags/2026-11-29_{154634,165340,171844,173452,181307,183304,184529}_arm`, `..._{172623,173947}_stiction`. bag은 git에 올리지 않는다.
- 이 보고서의 수치와 그림은 [2026-11-29_sim_arm_calibration.py](2026-11-29_sim_arm_calibration.py)가 출력한다. 인자는 마찰 probe 로그 [2026-11-29_friction_probe.log](2026-11-29_friction_probe.log)다. 이 로그는 [2026-11-29_friction_probe.py](2026-11-29_friction_probe.py)를 `~/IsaacSim_venv/bin/python`으로 돌린 출력이다.

```bash
source /opt/ros/lyrical/setup.bash
```

```bash
python3 reports/2026-11-29_sim_arm_calibration.py reports/2026-11-29_friction_probe.log
```

- sim run 하나 (터미널 셋):

```bash
~/IsaacSim_venv/bin/python sim/run_isaac.py --headless
```

```bash
ros2 launch turtlebot_bringup robot.launch.py mode:=virtual
```

```bash
python3 measure/scripts/run.py arm --no-camera
```
