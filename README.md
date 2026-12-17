# pp_tracker

ROS 2에서 **Pure Pursuit**와 **Stanley**로 같은 경로를 추종하고 두 제어기의 속도 명령을 비교합니다.

![직선, 원, 8자 경로와 각각의 시작점 및 끝점](docs/paths.png)

[경로 생성](pp_tracker/pp_tracker/path_utils.py) · [경로 발행](pp_tracker/pp_tracker/path_publisher.py) · [Pure Pursuit](pp_tracker/pp_tracker/pure_pursuit.py) · [Stanley](pp_tracker/pp_tracker/stanley.py)

## 동작 방식

`path_publisher`는 `odom` 좌표계에서 기준 경로를 1초마다 발행합니다. 제어기는 경로와 현재 위치를 받아 기본 20 Hz로 선속도와 각속도를 계산합니다.

| 토픽 | 메시지 | 역할 |
| --- | --- | --- |
| `/path` | `nav_msgs/Path` | 목표 경로 |
| `/odom` | `nav_msgs/Odometry` | 외부 시뮬레이터가 제공하는 위치와 자세 |
| `/cmd_vel` | `geometry_msgs/Twist` | 제어기가 출력하는 속도 명령 |
| `/lookahead_marker` | `visualization_msgs/Marker` | Pure Pursuit의 전방 목표점 |

## 빌드

ROS 2 환경을 불러온 Linux 터미널에서 실행합니다. `colcon`과 초기화된 `rosdep`이 필요합니다.

```bash
mkdir -p ~/pp_ws/src
cd ~/pp_ws
git clone https://github.com/Kim-todd77/pp_tracker.git src/pp_tracker
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --packages-select pp_tracker
source install/setup.bash
```

## 시뮬레이터에서 비교하기

시뮬레이터는 별도로 실행합니다. 새 터미널마다 ROS 2 환경과 `source ~/pp_ws/install/setup.bash`를 불러오세요.

**1. 경로 선택** · `circle`(기본값), `line`, `figure8` 중 하나를 지정합니다.

```bash
ros2 run pp_tracker path_publisher --ros-args -p path_type:=figure8
```

**2. 제어기 선택** · 별도 터미널에서 아래 명령 중 하나만 실행하세요. 두 제어기가 같은 `/cmd_vel`에 명령을 보냅니다.

```bash
# Pure Pursuit
ros2 run pp_tracker pure_pursuit --ros-args -p speed:=0.15 -p lookahead:=0.4

# Stanley를 비교할 때는 이전 제어기를 종료하고 초기 위치를 복원합니다.
ros2 run pp_tracker stanley --ros-args -p v:=0.15 -p k:=1.0
```

| 기본 설정 | Pure Pursuit | Stanley |
| --- | --- | --- |
| 선속도 | `speed` 0.15 m/s | `v` 0.30 m/s |
| 주요 조정값 | 전방 주시 거리 `lookahead` 0.4 m | 횡오차 이득 `k` 1.0 |
| 각속도 상한 | `max_w` 2.0 rad/s | `max_w` 1.5 rad/s |

예제는 속도를 0.15 m/s로 통일합니다. 각속도 상한도 맞추려면 두 명령에 `-p max_w:=1.5`를 추가하세요.

**3. 출력 확인** · RViz에서 Fixed Frame을 `odom`으로 설정하고 Path에 `/path`를 연결합니다. Pure Pursuit에서는 Marker에 `/lookahead_marker`도 추가하세요. 명령이 나오지 않으면 `ros2 topic hz /odom`과 `ros2 topic hz /path`로 입력을 확인합니다.

차량 모델에 따른 추종 오차는 [Bicycle_Models](https://github.com/Kim-todd77/Bicycle_Models)에서 별도로 실험할 수 있습니다.
