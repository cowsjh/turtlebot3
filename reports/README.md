# reports

실물과 가상 봇 비교 보고서. 각 보고서 끝의 "재현"에 데이터 위치와 분석 스크립트(`<날짜>_<주제>.py`)가 있다. 데이터(`measure/bags/`, `twin/logs/`)는 git에 올리지 않는다.

## 지금 상태 (2026-12-01 기준)

| 영역 | sim과 실물 차이 | 근거 |
| --- | --- | --- |
| 팔 raw step 응답 | joint2 peak 0.225 / 0.224 s, joint3 정착 0.19 / 0.16 s | 11-29 |
| 팔 강성, 전류 | joint3 강성 19.4 N·m/rad(sim 18.9), 전류당 토크 1.79 N·m/A(1.78) | 12-01 |
| 팔 정지 (천천히 접근) | 0.04° 이내 (lift), sim 0.17° 더 처짐 (back) | 12-01 |
| 팔 정지 (빠르게 들어 올린 뒤) | sim 0.5° 더 처짐, 그리퍼 끝 약 2 mm (반영 안 함) | 12-01 |
| 팔 명령 지연 (Parallel, fan-out) | 0–20 ms, step rms 0.32° | 12-01 |
| 리더암 텔레옵 | rms 0.28° (Wi-Fi가 붐비면 실물 명령이 최대 0.3 s 늦음) | 12-01 |
| 바퀴 (띄움) | 위치 기준 속도 0.1–0.3 %, 지연 0 ms | 12-01 |
| 제자리 회전 | 실효 바퀴 간격 sim 0.288 / 실물 0.287 m | 12-01 |
| LiDAR 거리 (0.55 m) | 1–2 mm. 방향 2.7°는 미확정 | 12-01 |
| 미측정 | 그리퍼 잡기, 카메라 영상, 바닥 미끄러짐 | |

## 보고서

| 날짜 | 보고서 | 결과 | 이후 바뀐 것 |
| --- | --- | --- | --- |
| 2026-11-29 | [sim arm calibration](2026-11-29%20sim%20arm%20calibration.md) | 팔 raw step 응답을 실물에 맞춤(armature, damping). 로봇 쪽 전체를 sim 시간(`/clock`)으로: GUI로 느리게 돌아도 결과가 같다 | 마찰 모델은 11-30에 방향별로 바뀜 |
| 2026-11-30 | [arm gear friction](2026-11-30%20arm%20gear%20friction.md) | 실물 기어 마찰은 back-drive 방향만 크다(정지 0.75–0.94 × 중력). 방향별 마찰로 처짐 joint2 1.70 → 1.19°(실물 0.95°). 전류 보정 0.74 삭제, link5 무게중심 이동 | joint2만 들어 올리는 방향 마찰이 큼(12-01 추 측정) |
| 2026-11-30 | [virtual robot review](2026-11-30%20virtual%20robot%20review.md) | 바퀴 가속을 실물처럼(반 속도 81 / 85 ms), 팔을 움직일 때 제자리 유지, 3 cm 큐브 잡기, LiDAR는 구독할 때만 렌더링 | 바퀴 적분 항이 windup을 일으켜 12-01에 조건부 적분, I 0.1로 바꿈 |
| 2026-12-01 | [digital twin](2026-12-01%20digital%20twin.md) | Parallel mode로 바퀴 windup, 팔 명령 경로(fan-out), 바퀴 콜리전(바깥 모서리 접지)을 고침. 관절 강성은 datasheet와 같음 | |
| 2026-12-05 | [depth noise](2026-12-05%20depth%20noise.md) | D435 depth frame 간 noise 실물 k 0.0055 /m (sim 0.0042 → subpixel 0.106으로 맞춤). 무광 면 구멍 없음. sim 렌더 depth k 0.0054로 확인. 고정 굴곡 1.6–3.8 mm와 LiDAR 대비 −13 mm offset(sim은 0, 실물 쪽 원인)은 미반영 | |

## 다시 돌리기

```bash
source /opt/ros/lyrical/setup.bash && python3 "reports/2026-12-01_digital_twin.py"
python3 "reports/2026-12-05_depth_noise.py"
```

11-29, 11-30 스크립트는 그때의 bag 경로와 코드 기준이라 지금 코드에서 그대로 돌아가지 않을 수 있다.
