## 요약

> 가상 봇 검수에서 나온 A 항목(정합성)과 B5(잡기), C1·C2(속도)를 처리했다. 그 과정에서 바퀴 모델을 새로 맞췄다.
> - 바퀴: 이제 실물처럼 가속한다. 반 속도까지 실물 81 ms, sim 85 ms다. 이전 sim은 한 step 만에 최고 속도가 됐다.
> - 바퀴: 팔을 움직여도 로봇이 서 있다(1.9 mm). 이전에는 바퀴가 위치를 붙잡지 못해 굴렀다.
> - 잡기: 3 cm 큐브를 집어 46 mm 들고 5초 동안 0.15 mm만 미끄러진다.
> - 속도: LiDAR를 구독할 때만 렌더링하자 headless 최고 속도가 실시간의 0.80배에서 1.15배가 됐다.

## 설정

- 환경: Isaac Sim 6.2.0 headless와 GUI, ROS 2 Lyrical, RTX 5060 Laptop 8 GB. 물리 200 Hz, 앱 갱신 한 번에 10 ms. 로봇 쪽은 sim 시간(`/clock`)으로 돈다.
- 점검 방법:
  - `sim/checks/*.py`: ROS 스택 없이 가상 OpenCR의 PTY에 dynamixel_sdk로 직접 붙는다. heartbeat, 목표 쓰기, gripper Goal Current를 plugin과 같은 방식으로 보낸다.
  - 전체 경로는 bringup과 `measure/scripts/run.py --sim-time`으로 확인했다.
- 실물 기준:
  - 바퀴: `measure/bags/2026-11-29_162848_wheel`(띄움, PC 직결), `171252_wheel`(Pi).
  - 정지마찰: `172623_stiction`.
- 모든 조건은 run 하나씩이다. 수치는 경향으로 읽는다.
- 로그: `reports/2026-11-30_logs/`. 각 점검 run의 결과 줄과, 상한 없이 잰 속도 측정 결과를 담았다.

## 결과

| 항목 | 이전 | 지금 | 실물 |
| --- | --- | --- | --- |
| 바퀴 0.1 m/s 반 속도 (cmd_vel stamp부터) | 55 ms (바닥, 한 step에 최고 속도) | 85 ms (띄움, board 쓰기 + 35 ms) | 81 ms (띄움) |
| 바퀴 최고 속도 / 목표 | 1.0 | 1.053 (띄움), 1.005 (바닥) | 0.997 |
| 바닥 3초 주행 (300 mm 목표) | — | 297 mm | — |
| 팔을 뻗었다 접을 때 로봇 이동 | 굴렀음 (위치 기준이 흔들려 정량 못 함) | 1.9 mm | — |
| 잡기: 닫힌 손가락 / 전류 | 0 mm까지 닫힘 (큐브를 못 잡음) | 5.2 mm (접촉) / 80 (상한) | — |
| 잡기: 들어 올림 / 5초 미끄러짐 / 속도 표준편차 | — | 46.1 mm / 0.15 mm / < 0.1 mm/s | — |
| Stop → Play 뒤 팔 | 리셋 자세에 멈춤 | 목표 [0.5, -1.0, 0.8, 0.3]로 돌아감 | — |
| torque off | 계속 버팀 | 전류 0, joint3 처짐 | 처짐 |
| scan stamp가 `/clock`보다 앞섬 | 5 ms | 0 (313개 중) | — |
| headless 최고 속도 (상한 없음) | 0.80 | 1.15 | — |

![바퀴 step 응답](2026-11-30%20wheel%20step%20real%20vs%20sim.png)

![sim 속도](2026-11-30%20sim%20speed.png)

## 문제

1. **바퀴가 실물보다 훨씬 빨리 반응하고, 서 있을 때 위치를 붙잡지 못했다.** sim 바퀴는 한 step(10 ms) 만에 목표 속도가 됐지만 실물은 약 85 ms에 걸쳐 올라간다. 위치를 붙잡는 힘이 없어서, 팔이 움직일 때 생기는 반작용에 로봇이 밀렸다.
2. **바퀴 위치 목표를 PhysX drive에 주면 바퀴가 한 바퀴에 한 번 튄다.** 3 rad/s로 달리면 2.1초마다 속도가 목표의 1.8배로 튀었다(`wheels_lift_drive_target.log`).
3. **headless에서도 LiDAR가 속도의 약 30%를 쓴다.** 상한 없이 돌려도 0.80배라 실시간에 못 미쳤다.
4. **GUI는 실시간의 0.49배다.** 뷰포트 해상도를 0.25배로 낮춰도 0.59배에 그친다.
5. **새로 알게 된 것들 (sim 동작은 정상):**
   - 팔을 수평으로 뻗으면 중력으로 joint2가 0.05 rad 처져서, 그리퍼 끝이 23 mm 낮아진다.
   - torque를 다시 켜면 가상 서보는 이전 목표로 돌아간다. 실물 XM430도 그런지는 확인하지 않았다.

## 원인

1. **확인:** sim 바퀴의 velocity drive damping 2.0은 실물 서보의 속도 P 항보다 50배 크고, 적분(I) 항이 없었다.
   - 실물 띄운 바퀴 step 8개에 "dead time + 1차" 모델을 맞추면 P 항은 0.041 N·m·s/rad다. 오차는 목표 속도의 4%다.
   - I 항은 하중이 없는 띄운 바퀴에서는 드러나지 않아 0으로 나온다. 그래서 실물 overshoot가 없는 범위 안에서 작게 정했다.
2. **확인:** Isaac은 바퀴 각도를 ±π 안으로 감아서 다룬다. 목표 위치가 감기는 경계를 넘는 step에서 오차가 2π로 잡힌다.
3. **확인:** RTX LiDAR는 구독자가 없어도 매 갱신 렌더링했다. LiDAR prim을 꺼 두면 0.80배가 1.13배로 오른다.
4. **확인:** GUI의 비용은 해상도보다 매 앱 갱신(100 Hz)마다 뷰포트를 한 번씩 그리는 데서 나온다.
5. **확인:** 처짐은 마찰 없는 P 서보라서 생긴다. 실물도 같은 구조다(정지마찰이 일부만 받친다). **가설:** torque on 동작은 실물에서 시험해야 가릴 수 있다.

## 해결 방법

1. **(적용, 검증) 바퀴 서보 PI 모델.**
   - drive damping 0.041(P 항, `WHEEL_DAMPING`).
   - 가상 OpenCR이 "누적 encoder 값이 속도 명령의 적분보다 뒤처진 만큼"에 비례하는 torque를 직접 넣는다(I 항 0.05 N·m/rad, `WHEEL_I_STIFFNESS`).
   - 결과: 반 속도 85 ms(실물 81 ms), 바닥 주행 297/300 mm, 팔을 움직일 때 1.9 mm. I 항을 0.1로 하면 overshoot가 9%, 0.05로 하면 5%다.
2. **(적용, 검증)** I 항을 PhysX 위치 목표 대신 감기지 않은 누적값 위의 torque로 넣는다. 튀는 현상(1.8배)이 사라졌다.
3. **(적용, 검증)** LiDAR도 `/scan` 구독이 있을 때만 렌더링한다. 구독이 없으면 1.15배, 있으면 10 Hz로 publish하고 0.78배다.
   - `run_isaac.py --fast`로 실시간 상한을 끌 수 있다.
   - 실시간 상한은 이제 보드 시계를 기준으로 한다. 예전에는 timeline 시간이 기준이라 Stop → Play 뒤 상한이 풀렸다.
4. **(미적용) 뷰포트 해상도 낮추기:** 효과가 작아(0.49 → 0.59배) 넣지 않았다.
   - 남은 방법은 앱 갱신 간격을 20 ms로 늘려 그리는 횟수를 반으로 줄이는 것이다.
   - 다만 `/clock`이 20 ms씩 건너뛰어 100 Hz 제어 주기가 흐트러진다. 정확도를 잃는 대가가 있어 결정이 필요하다.
5. **(다음)**
   - 실물 바닥에서 바퀴 응답과 이동 거리를 재서 I 항과 `MATERIALS`를 확인한다(measure 7·8번).
   - 실물에서 torque off → 팔을 손으로 옮김 → torque on 시험으로 가상 서보의 torque on 동작을 정한다.

함께 처리한 A 항목:
- Stop → Play 뒤 목표와 encoder 유지, torque off, `/clock` 하나로 통일, `/clock`이 없을 때 경고, stow 시간 제한, 계약 테스트 수정은 `7468ecd`에 있다.
- 범위 검사를 다시 켠 것은 `9e40104`에 있다. URDF joint2 하한은 -2.1이고, MoveIt은 -1.79를 유지한다.
- 바퀴 간격 0.288 / 0.287 불일치(A4)는 바닥 측정 뒤에 정리한다.

## 재현

- 수치와 그림: `python3 reports/2026-11-30_virtual_robot_review.py` (`source /opt/ros/lyrical/setup.bash` 먼저).
- 점검 (Isaac headless):

```bash
~/IsaacSim_venv/bin/python sim/checks/wheels.py
```

```bash
LIFT=1 ~/IsaacSim_venv/bin/python sim/checks/wheels.py
```

```bash
~/IsaacSim_venv/bin/python sim/checks/grasp.py
```

```bash
~/IsaacSim_venv/bin/python sim/checks/board.py
```
