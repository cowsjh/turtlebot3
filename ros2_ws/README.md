# ros2_ws

실물과 가상 봇이 같이 쓰는 ROS 2 스택(SBC 쪽). PC에서는 가상 봇과 mock, Pi에서는 실물을 띄운다.

| 패키지 | 내용 |
| --- | --- |
| `waffle_description` | `model/waffle.urdf`(메시 경로를 `package://`로 바꿔 설치)와 ros2_control xacro |
| `waffle_hardware` | ros2_control plugin `waffle_hardware/OpenCRSystem`: OpenCR(ID 200) control table을 100 Hz로 읽고 쓴다. 실물 `/dev/ttyACM0`, 가상 `/tmp/vopencr` |
| `waffle_bringup` | `robot.launch.py`(컨트롤러, LiDAR·D435 드라이버, 상태 확인), `move_group.launch.py`(MoveIt), `config/` |

## 빌드

```bash
sudo apt install ros-lyrical-dynamixel-sdk ros-lyrical-coin-d4-driver
```

```bash
(cd ros2_ws && source /opt/ros/lyrical/setup.bash && colcon build)
```

패키지 이름이 바뀐 뒤(2026-12-01 turtlebot → waffle)에는 `ros2_ws/build install log`를 지우고 빌드한다.

## bringup

```bash
source ros2_ws/install/setup.bash
```

실물(Pi):

```bash
ros2 launch waffle_bringup robot.launch.py
```

Isaac 가상 봇(`sim/run_virtual.py`가 `SIM READY`를 찍은 뒤):

```bash
ros2 launch waffle_bringup robot.launch.py mode:=virtual
```

하드웨어 없이:

```bash
ros2 launch waffle_bringup robot.launch.py mode:=mock
```

| 인자 | 기본 | 뜻 |
| --- | --- | --- |
| `mode` | `hardware` | `hardware` 실물, `virtual` Isaac 가상 보드, `mock` mock_components |
| `stow` | `true` | 컨트롤러가 뜨면 팔을 5초에 걸쳐 stow로 |
| `stereo` | `false` | D435 infra 1·2 켜고 emitter 끔 |
| `opencr_port` | 빈 값 | 비우면 `/dev/ttyACM0`(virtual은 `/tmp/vopencr`) |
| `lidar_port` | `/dev/ttyUSB0` | LDS-03 |
| `use_sim_time` | `true` | virtual에서만: Isaac `/clock`. 물리 없는 보드만 쓸 때 `false` |

화면에는 `bringup_status.py`의 확인 줄만 나온다:

```
[bringup] OK   OpenCR + servos  /joint_states 100 Hz, 7/7 joints
[bringup] OK   IMU  /imu ...
[bringup] OK   LiDAR  /scan ...
[bringup] OK   camera color  ...
[bringup] OK   camera depth  ...
[bringup] OK   odometry  /odom ...
[bringup] OK   controllers  6/6 active
[bringup] OK   arm to stow
[bringup] ==== BRINGUP READY ====
```

실패가 있으면 그 줄이 `FAIL`, 마지막이 노란 `BRINGUP UP WITH PROBLEMS: ...`다. 다른 노드의 시작 정보는 `~/.ros/log/<시각>/launch.log`에만 남는다. 경고·오류와 보드의 IMU 보정 안내("keep the robot still")는 화면에 나온다.

bringup을 꺼도 서보 torque는 유지되고 바퀴만 멈춘다. 팔이 처진 자세(joint2 -2.07, joint3 1.47 rad 근처)에서 다시 bringup해도 stow로 돌아온다.

## MoveIt

```bash
ros2 launch waffle_bringup move_group.launch.py
```

가상 봇에는 `use_sim_time:=true`를 붙인다. MoveIt은 `config/joint_limits.yaml`의 원래 관절 범위 안에서만 계획한다.

## 바로 움직여 보기

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"
```

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [joint1, joint2, joint3, joint4], points: [{positions: [0.5, -1.0, 0.8, 0.3], time_from_start: {sec: 2}}]}}"
```

그리퍼(손가락 위치 m, -0.0063 닫힘 끝, 0.0229 열림):

```bash
ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [gripper_left_joint], points: [{positions: [0.0229], time_from_start: {sec: 1}}]}}"
```
