# exts

Isaac Sim extension 세 개. `sim/run_virtual.py`가 이 폴더를 extension 경로에 넣고 켜므로 보통은 따로 다룰 일이 없다.

| extension | 하는 일 |
| --- | --- |
| `waffle.vopencr` | 가상 OpenCR. ROBOTIS 펌웨어 원본(`native/vendor/`, `native/waffle.patch` 적용)을 PC용 HAL 위에서 돌리고, Isaac 물리를 서보·IMU로 쓴다. SBC 쪽 ROS 스택은 PTY `/tmp/vopencr`에 실물 보드처럼 붙는다 |
| `waffle.sensors` | LiDAR(`/scan`)와 D435(`/camera/color/...`, `/camera/aligned_depth_to_color/...`), `/clock`. 누가 구독할 때만 렌더링한다 |
| `waffle.shadow` | Shadow mode: 실물 `/joint_states`·`/odom`을 asset에 써 넣는다(`twin/README.md`) |

## 처음 한 번: 가상 OpenCR 빌드

```bash
exts/waffle.vopencr/native/build.sh
```

결과는 `exts/waffle.vopencr/bin/libvopencr.so`(git 제외). 펌웨어 소스나 `waffle.patch`를 바꾸면 다시 빌드한다.

## GUI에서 직접 켜기

Window > Extensions에서 이 `exts/` 폴더를 경로에 추가하고 "Waffle virtual OpenCR", "Waffle sensor drivers"를 켠 뒤 씬을 열고 Play한다. Isaac은 ROS 2 Lyrical을 source한 셸에서 띄운다.

## 물리 없이 가상 OpenCR만

서보가 setpoint를 바로 따라간다. 펌웨어는 실제 시계로 돌고 `/clock`이 없다.

```bash
(cd exts/waffle.vopencr && python3 -m waffle.vopencr.native --port /tmp/vopencr)
```

이때 bringup은 `use_sim_time:=false`:

```bash
ros2 launch waffle_bringup robot.launch.py mode:=virtual use_sim_time:=false
```

## 펌웨어 계약 테스트

```bash
python3 exts/waffle.vopencr/tests/test_contract.py
```

## 설정 키 (carb settings)

| 키 | 기본 | 뜻 |
| --- | --- | --- |
| `/exts/waffle.vopencr/port` | `/tmp/vopencr` | PTY 경로 |
| `/exts/waffle.vopencr/command_delay_s` | 0 | 서보 명령 지연(`run_virtual.py --command-delay`) |
| `/exts/waffle.sensors/namespace` | 없음 | 센서 topic 앞에 붙임(Shadow mode는 `/twin`) |

가상 OpenCR의 물리 모델 값(팔 기어 마찰, 바퀴 속도 PI)은 `waffle.vopencr/waffle/vopencr/extension.py` 상단 상수에 근거와 함께 있다.
