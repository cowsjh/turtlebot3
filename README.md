# turtlebot — 가상 봇

```mermaid
flowchart LR
    subgraph ISAAC["Isaac Sim"]
        PHYS["관절 · IsaacImuSensor"]
        SENS["turtlebot.sensors<br/>LiDAR · D435"]
        OPENCR["가상 OpenCR<br/>(펌웨어 원본)"]
        PHYS <-->|"서보 setpoint / 관절 상태 · IMU"| OPENCR
    end
    subgraph SBC["SBC (실물과 같음)"]
        HW["ros2_control<br/>turtlebot3_manipulation_hardware"]
    end
    subgraph ROS["ROS 2 topic"]
        T1["/cmd_vel · /odom · /imu<br/>/joint_states · arm/gripper controller"]
        T2["/scan · /camera/color/image_raw<br/>/camera/aligned_depth_to_color/image_raw · /tf_static"]
    end
    OPENCR <-->|"PTY /tmp/vopencr<br/>DYNAMIXEL Protocol 2.0"| HW
    HW <--> T1
    SENS --> T2
```

## 준비

```bash
git lfs pull
```

```bash
exts/turtlebot.vopencr/native/build.sh
```

## Isaac Sim 실행

모든 터미널에서 먼저 ROS 2 Lyrical을 source한다.

```bash
source /opt/ros/lyrical/setup.bash
```

GUI로 실행:

```bash
~/IsaacSim_venv/bin/python sim/run_isaac.py
```

headless로 실행:

```bash
~/IsaacSim_venv/bin/python sim/run_isaac.py --headless
```

로그에 `[turtlebot.vopencr] board powered on`이 뜨고 약 8초 뒤 펌웨어 부팅이 끝난다.

## SBC 쪽 ROS 스택

```bash
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=virtual
```

## 확인

컨트롤러:

```bash
ros2 control list_controllers
```

topic 목록:

```bash
ros2 topic list
```

LiDAR (10 Hz):

```bash
ros2 topic hz /scan
```

카메라 (30 Hz, 구독해야 렌더링 시작):

```bash
ros2 topic hz /camera/color/image_raw
```

```bash
ros2 topic hz /camera/aligned_depth_to_color/image_raw
```

IMU (정지 시 z ≈ 9.8):

```bash
ros2 topic echo /imu --once
```

카메라 TF:

```bash
ros2 topic echo /tf_static --once
```

주행 (0.1 m/s 전진):

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"
```

```bash
ros2 topic echo /odom --field twist.twist.linear.x
```

## 그 밖의 실행

물리 없이 가상 OpenCR만 (서보가 setpoint를 바로 따라감):

```bash
(cd exts/turtlebot.vopencr && python3 -m turtlebot.vopencr.native --port /tmp/vopencr)
```

펌웨어 계약 테스트:

```bash
python3 exts/turtlebot.vopencr/tests/test_contract.py
```

로봇 asset 다시 빌드 (URDF·물리값·센서 변경 후):

```bash
~/IsaacSim_venv/bin/python sim/build_robot.py
```

실물 OpenCR 펌웨어 업로드:

```bash
firmware/flash.sh /dev/ttyACM0
```
