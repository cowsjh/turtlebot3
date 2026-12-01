# model

waffle-rmx52의 모델. ROS(`waffle_description`)와 Isaac asset(`sim/build_robot.py`)이 같은 파일을 쓴다.

| 파일 | 내용 |
| --- | --- |
| `waffle.urdf` | 링크, 관절, 관성, 콜리전. robot name `waffle_rmx52` |
| `waffle.srdf` | MoveIt 그룹, 자세(`stow`, 그리퍼 `open`·`close`), 충돌 검사 끄는 쌍 |
| `meshes/` | ROBOTIS Waffle Pi(`turtlebot3_waffle_pi/`), RMX52 팔(`open_manipulator_x/`), D435 마운트(`mount/`) |

## 고친 뒤

두 쪽을 다 다시 빌드한다.

```bash
~/IsaacSim_venv/bin/python sim/build_robot.py
```

```bash
(cd ros2_ws && source /opt/ros/lyrical/setup.bash && colcon build --packages-select waffle_description waffle_bringup)
```

실물에 반영하려면 Pi에서도 `git pull` 뒤 같은 colcon build를 한다.

## 실측으로 바꾼 값 (근거는 URDF 주석과 `measure/README.md`)

| 값 | 원본 → 지금 |
| --- | --- |
| 바퀴 반지름 | 0.033 → 0.0325 m (캘리퍼 65 mm) |
| 바퀴 콜리전 | 폭 18 mm 원통 → 폭 2 mm 원통 (실물 타이어처럼 가운데로 접지) |
| LiDAR yaw | 0 → 0.035 rad |
| link5 무게중심 | (0.055, 0, 0.007) → (0.024, 0, 0.009) m |
| 그리퍼 범위 | -0.0063 ~ 0.0229 m (닫힘 끝 · 열림) |
| joint2 하한 / joint3 상한 | -1.79 → -2.1, 1.38 → 1.55 rad (처진 팔에서 bringup 가능하게. MoveIt은 원래 범위) |
