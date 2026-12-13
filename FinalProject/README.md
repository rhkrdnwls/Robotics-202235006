# Final Project — 시뮬레이션에서 실제 로봇까지, ROS 2 자율주행 통합

- 작성자: 202235006 곽우진
- 수업: 로봇 자율주행: 고수준 판단 및 저수준 제어
- 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo (gz sim), Nav2 (NavFn + MPPI), slam_toolbox, ESP32 + FreeRTOS + micro-ROS (ESP-IDF v5.5.5), Groot2 v1.10.0
- 실제 로봇 파트(5장)는 2인 팀 작업이다. 팀원: 양OO (202135796) / 3-Task 펌웨어(`firmware/esp32_team_full`) 작성: 양OO / UART 전환·teleop 실물 테스트: 202235006 곽우진
- 발표 자료: [final_presentation.pdf](docs/final_presentation.pdf) / [final_presentation.pptx](docs/final_presentation.pptx)

## 목차
1. [최종 프로젝트 개요](#1-최종-프로젝트-개요)
2. [실행 방법](#2-실행-방법)
3. [필수 의존성](#3-필수-의존성)
4. [이론적 배경](#4-이론적-배경)
5. [파트 1 — 프로젝트 #1: 저수준 장애물 회피](#5-파트-1--프로젝트-1-저수준-장애물-회피)
6. [파트 2 — 3_lidar 탈출 기능 장애물 회피와 맵핑](#6-파트-2--3_lidar-탈출-기능-장애물-회피와-custom_world-맵핑)
7. [파트 3 — narrow_world 자율주행 (Costmap·MPPI 튜닝)](#7-파트-3--narrow_world-4개-방-자율주행)
8. [파트 4 — Behavior Tree (프로젝트 #2)](#8-파트-4--behavior-tree-프로젝트-2)
9. [파트 5 — 실제 로봇 하드웨어 자율주행](#9-파트-5--실제-로봇-하드웨어-자율주행)
10. [소스 코드 및 파일 설명](#10-소스-코드-및-파일-설명)
11. [결과 요약과 시연 영상](#11-결과-요약과-시연-영상)
12. [기타 참고 사항](#12-기타-참고-사항)

---

## 1. 최종 프로젝트 개요

수업에서 배운 내용을 하나의 자율주행 시스템으로 묶었다. 저수준(ESP32에서 LiDAR, 엔코더, 모터)부터 고수준(SLAM, AMCL, Costmap, MPPI, Behavior Tree)까지 단계적으로 만들고, Gazebo에서 검증한 파이프라인을 실제 PCB 로봇에 옮겼다.

| 파트 | 내용 | 결과 |
|---|---|---|
| 1 | ESP32 + LiDAR 저수준 장애물 회피 (FSM + 히스테리시스) | 실물 주행 성공 |
| 2 | `3_lidar` 탈출 기능 장애물 회피로 custom_world 맵핑 | 지도 `custom_map` 생성 |
| 3 | narrow_world 4개 방 자율주행 + Costmap·MPPI 튜닝 | 튜닝 전 2/4 → 튜닝 후 **4/4** |
| 4 | Behavior Tree 회복 행동 고도화 (Groot2) | 초기 위치 오류에서 원본 실패 → 수정본 **성공** |
| 5 | 실제 PCB 로봇 맵핑 + 자율주행 | USB(UART) 연결 + teleop으로 실물 모터 구동 (맵핑·자율주행은 미완) |

### 시스템 구조
![pipeline](docs/images/ros2_mcu_pipeline.png)

> 위 그림은 파트 5의 **설계 구조**다. 실제로는 USB(UART) 연결 + teleop 모터 구동까지 구현했고, LiDAR·엔코더 Task와 맵핑·자율주행은 남은 과제다(9.3).

Gazebo가 대신 해 주던 일(`/scan`, `/odom`, TF, `/cmd_vel` 실행)을 실제 로봇에서는 ESP32 펌웨어와 PC 노드가 나눠서 맡는다(9.1).

---

## 2. 실행 방법

### 2.1 설치 (git clone → cp → build)
```bash
git clone https://github.com/rhkrdnwls/Robotics-202235006.git ~/bootcamp/Robotics-202235006
F=~/bootcamp/Robotics-202235006/FinalProject/robot_navigation
WS=~/robot_navigation/colcon_ws
mkdir -p $WS/src $WS/map $WS/behavior_trees $WS/rviz

# 1) ROS 2 패키지
cp -r $F/colcon_ws/src/* $WS/src/

# 2) launch가 읽는 위치로 BT / 지도 / RViz 설정 복사 (경로를 코드에서 이 위치로 지정함)
cp $F/colcon_ws/behavior_trees/nav_to.xml $WS/behavior_trees/
cp $F/colcon_ws/map/*.yaml $F/colcon_ws/map/*.pgm $WS/map/
cp $F/colcon_ws/rviz/final_config.rviz $WS/rviz/

# 3) 커스텀 명령어 (arduino-ide, groot2, idfsh) — 1주차, 수업가이드 D/E/44
mkdir -p ~/robot_navigation/scripts && cp $F/scripts/* ~/robot_navigation/scripts/
chmod +x ~/robot_navigation/scripts/*
for s in arduino-ide groot2 idfsh; do sudo ln -sf ~/robot_navigation/scripts/$s /usr/local/bin/$s; done

# 4) 빌드 (반드시 워크스페이스에서)
cd $WS && colcon build --packages-select final_project 3_lidar 8_custom_config && source install/setup.bash
```
- 파트 2·3의 Gazebo 실행에는 이전 실습 패키지 `6_gazebo`(custom_world, narrow_world), `9_navigation`(월드 + 로봇 스폰, `/cmd_vel` 브리지 `Twist`)이 필요하다. 레포의 `261205_202235006/6_gazebo`, `261206_202235006/9_navigation`을 `$WS/src`에 복사해 함께 빌드한다.
- `final_project/worlds/`는 보관용이라 `setup.py`에 넣지 않았다.

### 2.2 파트 2 — custom_world 맵핑 (3_lidar)
```bash
ros2 launch 8_custom_config custom_slam.launch.py          # Gazebo + slam_toolbox + RViz (+ simple_recovery_oa)
ros2 run 3_lidar simple_recovery_oa                        # launch에 포함되어 있지 않은 경우에만
ros2 run nav2_map_server map_saver_cli -f $WS/map/custom_map
```

### 2.3 파트 3·4 — narrow_world 자율주행 (시뮬레이션)
```bash
ros2 launch 9_navigation narrow_nav_world.launch.py                                  # 터미널 1: Gazebo (스폰 0, 0)
rviz2 -d ~/robot_navigation/colcon_ws/rviz/final_config.rviz                         # 터미널 2
ros2 launch final_project nav_bringup_final.launch.py \
  map:=$HOME/robot_navigation/colcon_ws/map/narrow_map.yaml use_sim_time:=true       # 터미널 3: Nav2 + 수정 BT
```
RViz에서 2D Pose Estimate를 (0, 0), +x 방향으로 찍고 2D Goal Pose로 방을 지정한다. 방 중심: 북 (6.9, 0), 남 (−6.9, 0), 서 (0, 6.9), 동 (0, −6.9).

### 2.4 파트 5 — 실제 로봇

**펌웨어 빌드·플래시** (USB 시리얼 UART 방식, `firmware/esp32` = 강사 제공 `motor_teleop`을 UART로 바꾼 버전)
```bash
cp -r $F/firmware/esp32 ~/robot_navigation/firmware/
idfsh
cd ~/robot_navigation/firmware/esp32
idf.py set-target esp32 && idf.py clean-microros && idf.py reconfigure
idf.py menuconfig    # micro-ROS network interface: "Micro XRCE-DDS over UART", UART Settings 전부 -1
idf.py build && idf.py -p /dev/ttyUSB0 flash      # monitor 사용 금지 (USB를 Agent가 사용)
```

**PC (ROS 2)**
```bash
export ROS_DOMAIN_ID=16
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200 -v6   # 터미널 1
# ESP32 리셋 → teleop: ros2 run teleop_twist_keyboard teleop_twist_keyboard
# (아래는 3-Task 펌웨어 esp32_team_full 사용 시) ros2 topic list 에 /scan /odom 확인

# 맵핑: 터미널 2
ros2 launch final_project full_navigation.launch.py slam:=True
ros2 run teleop_twist_keyboard teleop_twist_keyboard                 # 터미널 3: 손으로 운전하며 맵핑
ros2 run nav2_map_server map_saver_cli -f $WS/map/final_map          # 다 그렸으면 저장

# 자율주행: 터미널 2 (final_map 사용)
ros2 launch final_project full_navigation.launch.py
```
- `full_navigation.launch.py` 한 줄로 `pcb_robot_state_publisher`, `odom_dynamic_tf`, `nav_bringup_final`(Nav2), `rviz2 -d final_config.rviz`가 모두 실행된다.
- `ROS_DOMAIN_ID`는 펌웨어의 값과 PC 터미널의 값이 같아야 한다.

---

## 3. 필수 의존성

| 구분 | 패키지 |
|---|---|
| apt | `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`, `ros-jazzy-slam-toolbox`, `ros-jazzy-robot-state-publisher`, `ros-jazzy-ros-gz`, `ros-jazzy-turtlebot3-gazebo`, `ros-jazzy-teleop-twist-keyboard` |
| 워크스페이스 | `final_project`, `3_lidar`, `8_custom_config`, `6_gazebo`, `9_navigation`, `micro_ros_agent` (micro-ROS Agent 빌드) |
| 펌웨어 | ESP-IDF v5.5.5 (EIM), `micro_ros_espidf_component` |
| 도구 | Groot2 v1.10.0, Arduino IDE 2.x (프로젝트 #1), ffmpeg (영상 편집) |

---

## 4. 이론적 배경

### 4.1 TF 트리 — 누가 어떤 변환을 만드는가
```
map ──(AMCL / slam_toolbox)──▶ odom ──(odom_dynamic_tf, /odom)──▶ base_footprint ──(URDF, 정적)──▶ base_link ──▶ base_scan
```
- `map → odom`: 지도와 스캔을 비교해 오도메트리의 누적 오차를 보정한다(localization).
- `odom → base_footprint`: 엔코더로 계산한 누적 이동량(오도메트리). 연속적이지만 시간이 지날수록 오차가 쌓인다.
- `base_footprint → base_scan`: 로봇에 고정된 센서 위치. 변하지 않으므로 `/tf_static`으로 한 번만 방송한다.

### 4.2 차동 구동 오도메트리
```
바퀴 회전각   = 2π × count / COUNT_PER_REV          (COUNT_PER_REV = 2083 × 4 = 8332, 4체배)
바퀴 이동거리  s_R, s_L = r × 회전각                    (r = 0.0325 m)
로봇 이동거리  Δs = (s_R + s_L) / 2
방향 변화     Δθ = (s_R − s_L) / L                       (L = 0.145 m)
위치 변화     Δx = Δs·cos(θ + Δθ/2),  Δy = Δs·sin(θ + Δθ/2)
cmd_vel → 바퀴:  v_R = v + ωL/2,  v_L = v − ωL/2
```
- Quadrature 엔코더는 A, B 두 신호가 90° 어긋나 있다. 두 신호의 모든 엣지를 세는 4체배는 한 주기에 4번 카운트해 가장 정밀하고, A/B 순서로 회전 방향을 안다.

### 4.3 파티클 필터 기반 Localization (AMCL)
- 파티클 하나 = 로봇 위치 가설. 오도메트리로 이동시키고(예측), 각 파티클 위치에서 예상한 스캔과 실제 스캔을 비교해 가중치를 주고(갱신), 가중치에 따라 다시 뽑는다(리샘플링).
- 로봇이 0.25 m 이동하거나 0.2 rad 회전해야 갱신한다. 그래서 제자리 회전은 이동 없이 갱신을 늘리는 회복 행동이 된다.
- 리샘플링이 반복되면 파티클이 한곳에 몰리는 다양성 저하가 생긴다. 틀린 곳에 몰리면 스스로 회복하지 못한다.

### 4.4 Costmap
- 값: 0(자유) / 1~252(inflation, 장애물에서 멀수록 작음) / **253 INSCRIBED**(로봇 중심이 오면 충돌) / 254 LETHAL(장애물) / 255 미지.
- 레이어: Static(지도) + Obstacle/Voxel(센서) + Inflation(비용 확산).
- `robot_radius` = 253의 범위, `inflation_radius` = 비용을 칠하는 범위, `cost_scaling_factor` = 비용이 줄어드는 속도(클수록 가파름).
- Global Costmap은 지도 전체에서 경로 계획(NavFn)에, Local Costmap은 로봇 주변 3×3 m에서 실시간 회피(MPPI)에 쓴다.

### 4.5 MPPI (Model Predictive Path Integral)
- 매 주기 수천 개의 속도 시퀀스를 무작위로 만들어 앞으로의 궤적을 예측하고, 여러 critic 비용의 합이 가장 낮은 궤적들을 가중 평균해 다음 속도 명령을 낸다.
- critic은 서로 당긴다. 예: PathAlign(경로에 붙어라) ↔ Cost(장애물에서 멀어져라). 조합의 균형이 주행 성격을 정한다(7.4).

### 4.6 Behavior Tree
- 루트에서 tick을 내려보내고 각 노드가 SUCCESS / FAILURE / RUNNING을 반환한다. Sequence(AND), Fallback(OR), RecoveryNode(메인 실패 시 회복 후 재시도), RoundRobin(회복 행동을 돌아가며 하나씩), PipelineSequence(RUNNING인 자식을 끊지 않음).
- FSM은 상태가 늘면 전이가 폭발적으로 늘지만 BT는 노드를 추가해도 기존 구조에 영향이 적어 예외 처리가 많은 내비게이션에 적합하다.

### 4.7 RTOS와 micro-ROS
- RTOS(FreeRTOS)는 일정한 주기와 우선순위를 보장한다. Task 상태: Running / Ready / Blocked. 높은 우선순위 Task가 준비되면 실행 중인 Task를 끊고(context switching) 먼저 실행한다.
- `vTaskDelayUntil`은 Task의 실행 시작 시각 기준으로 주기를 지켜, 오도메트리·모터 제어처럼 일정한 주기가 중요한 Task에 쓴다.
- micro-ROS는 MCU용 ROS 2다. ESP32(Client)가 PC의 Agent를 통해 DDS 네트워크에 참여해 토픽을 발행·구독한다. 연결은 UART(USB 선, 안정적) 또는 UDP(Wi-Fi, 무선이지만 유실 가능).

---

## 5. 파트 1 — 프로젝트 #1: 저수준 장애물 회피

![project1](docs/images/project1/project1_algorithm.png)

ESP32가 LiDAR 패킷을 직접 읽어 장애물을 피하는 저수준 주행이다 (ROS 없음, `term_project.ino`).

| 단계 | 내용 |
|---|---|
| 수신 | `Serial2` 230400 bps. 헤더 `0x54`를 찾아 47 byte씩 자르고(framing), 리틀 엔디언으로 시작/끝 각도와 12개 거리를 읽는다. 거리 0과 낮은 신뢰도는 버린다 |
| 감시 영역 | LiDAR는 0°가 로봇 뒤쪽이라 정면은 180°. 150°~210°(정면 ±30°)를 10° × 6칸으로 나눠 칸마다 평균 거리 저장 |
| MOVE | 좌·우 바퀴 전진 (PWM duty 150). 전방 < 250 mm → 좌/우 3칸 평균을 비교해 넓은 쪽을 정하고 TURN |
| TURN | 정한 방향으로 제자리 회전 (duty 180, 마찰이 커서 직진보다 높게). 방향은 진입 순간 한 번만 정해 좌우로 흔들리지 않게 함 |
| 종료 | 전방 400 mm 안이 0.3초 동안 비어 있으면 MOVE. 시작(250)과 종료(400) 기준을 다르게 둔 **히스테리시스**로 경계에서 떨지 않음. 시간은 `delay()` 대신 `millis()`로 재서 LiDAR 수신을 멈추지 않음 |

- 진행 중 고친 점: 한 방향으로만 돌던 것을 넓은 쪽 회전으로 개선, 좁은 곳에서 회전이 끝나지 않아 종료 거리 500 → 400 mm, 전방을 다 훑은 직후에 방향을 정하도록 수정, 매 바퀴 전체 출력을 없애 수신 지연 제거.
- 시연 영상: [`project1_drive.mp4`](docs/videos/project1_drive.mp4)

---

## 6. 파트 2 — `3_lidar` 탈출 기능 장애물 회피와 custom_world 맵핑

### 6.1 개요
`3_lidar/simple_recovery_oa.py`는 `/scan`과 `/odom`만으로 장애물을 피해 돌아다니는 반응형 주행 노드다. 지도나 경로 계획 없이 FSM으로 동작하며, 코너나 막다른 곳에 갇히면 스스로 빠져나온다. 이 노드로 `custom_world.world`를 주행하며 slam_toolbox로 `custom_map`을 만들었다.

### 6.2 FSM
![FSM](docs/images/project2/fsm_escape_oa.png)

| 상태 | 하는 일 | 전이 조건 |
|---|---|---|
| **MOVE** | 0.15 m/s 직진. 옆(30°~90°)이 0.25 m보다 가까우면 반대쪽으로 0.3 rad/s 꺾으며 직진 | 전방(±30°) ≤ 0.35 m → 갇힘 아니면 **TURN**, 갇힘이면 **BACKUP** |
| **TURN** | 좌/우 평균 거리가 넓은 쪽으로 0.4 rad/s 제자리 회전 | 전방 > 0.50 m → **MOVE** / 10초 돌아도 안 열리면 → **BACKUP** |
| **BACKUP** | 0.1 m/s 후진 | 0.25 m 후진 또는 4초 또는 뒤(150°~210°) < 0.2 m → **ESCAPE_TURN** |
| **ESCAPE_TURN** | 넓은 쪽으로 120° 회전 (P 제어) | 남은 각도 ≤ 0.05 rad → 회전 기록 초기화 후 **MOVE** |

**갇힘 판단:** MOVE에서 회전을 시작할 때마다 `(시간, x, y)`를 저장한다. 최근 10초 안에 회전이 3번 이상인데 첫 회전 위치에서 0.3 m도 못 벗어났으면 갇힌 것으로 본다.

### 6.3 코드 리뷰
| 부분 | 내용 |
|---|---|
| `scan_callback()` | 스캔이 올 때마다(5 Hz) 한 번씩 제어하는 루프. 전방(`r[0:30]`+`r[-30:]`), 옆(`r[30:90]`, `r[-90:-30]`), 뒤(`r[150:210]`)로 나눠 계산 후 상태별 `handle_*()` 호출, `/cmd_vel`(TwistStamped) 발행 |
| `clean()` | `inf` → `range_max`, `nan`·0 이하는 버림. `inf`를 그대로 평균 내면 넓은 쪽 판단이 틀어짐 |
| `normalize_angle()` | `atan2(sin, cos)`로 −π~π. 179°와 −179°의 차이를 짧은 쪽으로 계산 |
| `handle_turn()` | 고정 각도가 아니라 앞이 0.50 m 넘게 열릴 때까지 회전 (0.35 시작 / 0.50 종료 히스테리시스) |
| `handle_escape_turn()` | `w = 1.5 × 남은 각도` (0.15~0.4 rad/s) P 제어 |
| `is_stuck()`, `record_turn()` | 갇힘 판단 |
| `change_state()` | 상태가 바뀔 때만 `[이전 -> 다음] 이유` 로그 |

### 6.4 처음 코드에서 고친 점
| # | 문제 | 원인 | 수정 |
|---|---|---|---|
| 1 | 제자리에서 계속 회전 | 5 Hz × 0.6 rad/s = 한 번에 0.12 rad > 도착 범위 폭 0.1 rad → 목표를 건너뜀 | ESCAPE_TURN은 P 제어, TURN은 "앞이 열릴 때까지", 속도 0.6 → 0.4 |
| 2 | 갇히지 않았는데 BACKUP | 30° 회전으로 부족해 TURN을 반복 → 갇힘 기록이 쌓임 | 1번 수정으로 벽 하나당 기록 1번 |
| 3 | 옆 벽을 긁음 | 전방 ±30°만 확인 | 옆 0.25 m 이내면 반대로 꺾기 |
| 4 | 사방이 막히면 끝없이 회전 | 종료 조건이 각도뿐 | TURN 10초 초과 시 BACKUP |

### 6.5 맵핑과 SLAM 파라미터
첫 시도에서 구석의 제자리 회전 직후 방 전체가 비스듬히 겹쳐 그려졌다. slam_toolbox가 `minimum_travel_distance/heading: 0.05`라 약 3°마다 스캔을 지도에 추가했고, 벽 두 개만 보이는 구석에서 각도 매칭 오류가 쌓였다. 둘 다 **0.2**로 늘려 해결했다(`8_custom_config/config/mapper_params_online_async.yaml`).

| 수정 전 (지도 깨짐) | 수정 후 (`custom_map`) |
|---|---|
| ![](docs/images/project2/map_broken.png) | ![](docs/images/project2/custom_map.png) |

- 시연 영상: [`mapping.mp4`](docs/videos/mapping.mp4) (약 5분 20초 주행을 16배속으로 편집, 20초)
- 한계: 반응형 주행이라 안 가본 곳을 찾아가지 않아 대각선 벽 뒤 좁은 공간 등이 미탐색으로 남았다. frontier 탐색을 더하면 개선할 수 있다.

---

## 7. 파트 3 — narrow_world 4개 방 자율주행

### 7.1 환경
가운데 방에서 통로 4개가 십자로 뻗고 끝에 방이 있다. 북쪽 통로(0.75 m)에는 상자 두 개 사이 **약 0.31 m 틈**, 서쪽 통로 끝에는 원기둥(r 0.15), 동쪽은 원기둥 4개 슬라럼, 남쪽은 장애물 없음.

### 7.2 튜닝 전 문제
| 방 | 증상 | 원인 |
|---|---|---|
| 북 (0.31 m 틈) | 경로가 아예 안 나옴 (`failed to plan`) | `robot_radius` 0.22 → 틈 양쪽에서 0.22씩 253으로 칠해져 틈이 완전히 막힘 (0.22×2 > 0.31) |
| 서 (원기둥) | 원기둥 앞에서 좌우로 떨다 `Failed to make progress` | `inflation_radius` 0.7이 통로 전체를 고비용으로 덮어 MPPI가 틈을 지나는 궤적을 모두 비싸다고 판단 |
| 남, 동 | 성공 | 통로가 넓음 |

| 튜닝 전 (서쪽 원기둥 앞) | 튜닝 후 (같은 위치) |
|---|---|
| ![](docs/images/project3/narrow_before.png) | ![](docs/images/project3/narrow_after.png) |

튜닝 전 가운데 교차로: 통로 전체가 빨강·보라(고비용)로 덮여 있다.
![](docs/images/project3/narrow_before_center.png)

### 7.3 Costmap 튜닝 — Local과 Global을 다르게 둔 이유
| 파라미터 | 기본 | Global | Local | 이유 |
|---|---|---|---|---|
| `robot_radius` | 0.22 | **0.10** | **0.10** | 0.31 m 틈을 지나려면 반지름 < 0.155. burger 실제 크기(0.105)에 맞춤 |
| `footprint_padding` | 0.01 | **0.0** | **0.0** | 기본 1 cm가 해상도 5 cm 지도에서 틈 양쪽을 한 칸씩 더 막음 |
| `inflation_radius` | 0.7 | **0.25** | **0.15** | Global: 벽 근처만 비싸게 해 경로를 통로 가운데로 유도. Local: 원기둥 옆 틈도 지나갈 만한 곳으로 보이게 좁게 |
| `cost_scaling_factor` | 3.0 | **6.0** | **10.0** | Local을 더 가파르게: 장애물 바로 옆만 비싸고 조금만 떨어져도 거의 0 |

- **Global = 넓고 완만하게 → "통로 가운데로 가라"**, **Local = 좁고 가파르게 → "부딪히지만 마라"**로 역할을 나눴다.
- Local을 Global처럼 넓게 두면 좁은 곳에서 모든 궤적이 고비용이 되어 MPPI가 멈추고, Global을 Local처럼 좁게 두면 경로가 벽에 붙어 실제 주행에서 스친다.

### 7.4 MPPI — critic 조합의 영향
| 조합 | 서로 당기는 방향 | narrow_world에서 |
|---|---|---|
| PathAlign(14.0)·PathFollow(5.0) ↔ CostCritic(3.81) | 경로에 붙어라 ↔ 장애물에서 멀어져라 | Path 쪽이 강해 틈처럼 길이 하나뿐인 곳을 잘 지나간다. 튜닝 전에는 Local inflation이 넓어 CostCritic 비용이 모든 궤적에 커져 원기둥 앞에서 떨었고, Local을 가파르게 바꾸자 CostCritic이 실제로 가까운 궤적만 걸러내 균형이 맞았다 |
| Goal(1.4 m 안) ↔ Path 계열 | 목표 1.4 m 안에서는 목표로 바로 ↔ 밖에서는 경로 따라 | 방 입구에서 목표 쪽으로 일찍 꺾어 모서리를 깎으려는 경향. 방이 넓어 문제는 없었음 |
| PreferForward(5.0) ↔ Constraint | 후진 억제 + 속도 한계 | 막다른 방에서 뒤쪽 목표는 후진 대신 제자리 회전 |

critic 가중치는 기본값을 유지했다. 코스트맵 모양을 바꾸는 것만으로 PathAlign과 CostCritic의 균형이 맞아 4개 방을 모두 통과했기 때문이다.

### 7.5 결과
- 튜닝 전 2/4 (북·서 실패) → 튜닝 후 **4/4** (남 → 동 → 서 → 북 연속, 약 3분, 회복 행동 0회)
- 시연 영상: [`narrow_after_tuning.mp4`](docs/videos/narrow_after_tuning.mp4) (4배속), 비교용 [`narrow_before_tuning.mp4`](docs/videos/narrow_before_tuning.mp4)
- 참고: 튜닝 전 실패 직후 BT의 전역 재위치 추정이 실행되자 십자 대칭 구조 때문에 다른 팔로 잘못 수렴해 위치를 잃었다(8.5 한계).

---

## 8. 파트 4 — Behavior Tree (프로젝트 #2)

### 8.1 원본 BT
![original](docs/images/project4/bt_original.png)

`RecoveryNode(6)` 아래 메인(PipelineSequence: 1 Hz 경로 재계산 + FollowPath)과 회복(ReactiveFallback: GoalUpdated / RoundRobin)이 있다. RoundRobin은 실패할 때마다 코스트맵 비우기 → 90° 회전 → 5초 대기 → 후진을 하나씩 돌아가며 실행한다. 위치를 크게 잃으면 90° 회전과 코스트맵 비우기로는 회복되지 않는다.

### 8.2 수정 BT
![modified](docs/images/project4/bt_modified.png)

| 바꾼 것 | 원본 | 수정 | 이유 |
|---|---|---|---|
| 재시도 | 6 | **8** | 회복 기회 증가 (대신 못 가는 목표에서 포기가 늦어짐) |
| 회복 2 | 90° 회전 | **후진(ForceSuccess) → 360° 회전** | 벽에 붙은 채 회전하면 실패할 수 있어 공간부터 확보. 360°로 AMCL 갱신 약 31번. 후진이 실패해도 회전은 하도록 ForceSuccess |
| 회복 3 | 5초 대기 | **3초** | 신속한 복구 |
| 회복 4 | 후진 | **ReinitializeGlobalLocalization → 360° 회전 → 글로벌 코스트맵 비우기** | 파티클을 지도 전체에 다시 뿌려 다양성 저하 해결. 위치가 거의 맞을 땐 손해라 마지막 순서 |

### 8.3 결과 (초기 위치를 약 2.9 m, 100° 틀리게 설정)
| | 원본 | 수정 |
|---|---|---|
| 결과 | ❌ 25.7초에 `Goal failed` (재시도 6회 소진) | ✅ 49.4초에 `Goal succeeded` |
| 회복 | 비우기·90° 회전 반복, 위치 회복 못 함 | 4번째 회복(전역 재위치 추정) 후 7초 만에 수렴 → 경로 재계획 성공 |

- 시연 영상: [`project2_original.mp4`](docs/videos/project2_original.mp4), [`project2_modified.mp4`](docs/videos/project2_modified.mp4)
- BT 파일: `robot_navigation/colcon_ws/behavior_trees/nav_to.xml` (자세한 설명은 레포 `project2/README.md`)

### 8.4 한계
전역 재위치 추정은 대칭 구조 지도에서 비슷한 다른 장소로 수렴할 수 있다. 실제로 십자 대칭인 narrow_world에서 그렇게 됐다(7.5). 위치 오차 크기를 판단하는 조건 노드를 두고, 오차가 클 때만 실행하도록 개선할 수 있다.

---

## 9. 파트 5 — 실제 로봇 하드웨어 자율주행

### 9.1 시뮬레이션 → 실제 로봇: 무엇을 대신 만들어야 하나
| 데이터 | Gazebo에서는 | 실제 로봇에서는 |
|---|---|---|
| `/scan` | gpu_lidar 센서 | ESP32 LiDAR Task가 LD06 패킷 → 360칸 LaserScan (`frame_id: base_scan`) |
| `/odom` | DiffDrive 플러그인 | ESP32 제어 Task가 엔코더로 4.2절 계산 → Odometry (`odom` → `base_footprint`) |
| TF `odom → base_footprint` | ros_gz_bridge | PC `odom_dynamic_tf`가 `/odom`을 TF로 방송 |
| TF `base_footprint → base_scan` | TurtleBot3 URDF | PC `pcb_robot_state_publisher` + `pcb_robot.urdf` (정적) |
| `/cmd_vel` 실행 | DiffDrive 플러그인 | ESP32가 `v ± ωL/2` → PWM |
| 시간 | `/clock`, `use_sim_time: true` | 실제 시간, `use_sim_time: false` |
| 로봇 크기 | burger 반지름 0.105 m | PCB 0.20 × 0.1115 m + 바퀴 → 반지름 약 0.145 m → `full_navigation`에서 `robot_radius: 0.15`로 덮어씀 |

### 9.2 `main.cpp` — RTOS Task 설계
아래는 팀 3-Task 펌웨어(`firmware/esp32_team_full`, ESP-IDF + FreeRTOS + micro-ROS Wi-Fi UDP)의 설계다. 실제 시연에서 플래시한 `firmware/esp32`는 강사 제공 `motor_teleop`을 UART로 바꾼 버전이다(9.3).

| Task | 코어 | 우선순위 | 주기 | 하는 일 |
|---|---|---|---|---|
| `control_task` | 1 | **7 (최고)** | 20 ms (50 Hz, `vTaskDelayUntil`) | 엔코더 4개 → 좌/우 이동량 → 오도메트리 적분 → `/cmd_vel` → 좌/우 목표 속도 → PWM |
| `lidar_task` | 1 | 6 | UART 데이터가 올 때마다 (block) | LD06 패킷 동기화(0x54 0x2C) → CRC 검사 → 12점 각도 보간 → 1° × 360칸 → 한 바퀴마다 공유 버퍼로 |
| `micro_ros_task` | 0 | 5 | 루프 (executor spin 5 ms) | Agent 연결, `/odom` 20 Hz 타이머 발행, `/scan` 한 바퀴마다 발행, `/cmd_vel` 구독, 시간 동기화, 연결 감시 |

**설계 이유**
- **제어가 가장 높다:** 속도 = 거리 / 시간이라 주기가 흔들리면 속도 측정과 오도메트리가 바로 틀어진다. `vTaskDelayUntil`로 시작 시각 기준 주기를 지키고, 실제 경과 시간 `dt`도 `esp_timer`로 재서 쓴다. `/cmd_vel`이 0.5초 넘게 오지 않으면 스스로 정지한다(Wi-Fi 끊김 대비).
- **LiDAR가 그다음:** 230400 bps로 초당 약 23 KB가 들어와 UART 버퍼가 넘치기 전에 읽어야 한다. 데이터가 없을 때는 `uart_read_bytes`에서 block되어 CPU를 양보하므로 제어 Task를 굶기지 않는다.
- **통신이 가장 낮다:** Wi-Fi 지연은 들쭉날쭉하다. 통신이 멈춰도 제어와 LiDAR는 계속 돈다.
- **코어 분리:** ESP-IDF의 Wi-Fi 내부 Task가 코어 0에서 돌기 때문에 시간에 민감한 제어·LiDAR는 코어 1에 고정했다.
- **Task 간 데이터:** `g_odom`(제어 → 통신), `g_cmd`(통신 → 제어), `g_scan_ranges`(LiDAR → 통신)를 `portMUX` 스핀락으로 보호한다. 임계구역에서는 복사만 하고 계산과 발행은 밖에서 한다.

**세부 구현**
- **엔코더:** GPIO 인터럽트 대신 ESP32 하드웨어 펄스 카운터(PCNT)로 A·B 모든 엣지를 센다(4체배, 2083 × 4 = 8332 count/rev). 바퀴 4개 × 4체배를 인터럽트로 세면 CPU 부담이 크다.
- **모터:** `v_L,R = v ∓ ωL/2`(L = 0.145 m) → 피드포워드(데드밴드 PWM 45 + 500 × |v|) + 속도 PI 제어. 샘플 `motor_teleop`의 비율 섞기(`linear − angular`) 대신 물리 공식을 써서 Nav2가 낸 속도와 실제 속도를 맞췄다.
- **LiDAR 좌표:** LD06은 시계 방향, 0° = 로봇 뒤쪽이고 ROS LaserScan은 반시계 방향, 0 = 앞이라 `ROS 각도 = 180° − LiDAR 각도`로 바꾼다. 1° 칸에 점이 여러 개면 가까운 값, 측정 없는 칸은 `inf`.
- **QoS와 시간:** LaserScan(약 1.5 KB)은 UDP 패킷 하나(512 B)보다 커서 조각 전송이 되는 Reliable로 발행한다. Agent와 시간을 동기화해 PC 시간 기준 stamp를 찍는다(30초마다 재동기화).
- `ROS_DOMAIN_ID`, Wi-Fi SSID/비밀번호, Agent IP는 `main.cpp` 상단과 `menuconfig`에서 설정한다.

### 9.3 맵핑과 자율주행 결과
| 단계 | 결과 | 내용 |
|---|---|---|
| Wi-Fi(UDP) 연결 | ❌ | ESP32가 핫스팟에 접속하지 못함(`AP fail`) → UART로 전환 |
| USB(UART) 연결 | ✅ | micro-ROS custom transport(UART0), `app-colcon.meta`의 `RMW_UXRCE_TRANSPORT=custom`, menuconfig "Micro XRCE-DDS over UART" |
| teleop 실물 구동 | ✅ | 강사 제공 `motor_teleop`을 UART로 변경(Wi-Fi 접속 코드 → `rmw_uros_set_custom_transport`, UART0 로그 비활성화) → `teleop_twist_keyboard`의 `/cmd_vel`로 4바퀴 구동 |
| 맵핑·자율주행 | ❌ | 시간 내에 3-Task 펌웨어(`/scan`, `/odom`, `/cmd_vel`)를 UART로 올려 검증하지 못함 |

**문제와 해결**
- flash 중 `could not open port` / 부트 모드 에러: USB 재연결, 로봇 배터리 OFF 후 BOOT 버튼을 누른 채 flash
- 빌드 에러 `driver/ledc.h ... esp_driver_ledc`: `main/CMakeLists.txt`의 `REQUIRES`에 드라이버 추가
- UART에서 ESP 로그가 통신과 같은 UART0로 나가면 패킷이 깨짐 → `esp_log_level_set("*", ESP_LOG_NONE)`

**남은 과제:** 3-Task 펌웨어를 같은 방식으로 UART로 바꿔(921600 bps, LaserScan·Odometry 대역폭 확보) `full_navigation.launch.py slam:=True`로 맵핑 → `final_map` → 자율주행

- 시연 영상: [`project5_teleop.mp4`](docs/videos/project5_teleop.mp4)

---

## 10. 소스 코드 및 파일 설명

```
FinalProject/
├── README.md
├── docs/
│   ├── images/        project1_algorithm, fsm_escape_oa, custom_map, map_broken, narrow_before/after,
│   │                  bt_original, bt_modified, ros2_mcu_pipeline
│   ├── videos/        project1_drive, mapping, narrow_before_tuning, narrow_after_tuning,
│   │                  project2_original, project2_modified, project5_teleop
│   └── final_presentation.pdf / .pptx   발표 자료
└── robot_navigation/
    ├── colcon_ws/
    │   ├── src/
    │   │   ├── final_project/     최종 ROS 2 패키지 (아래)
    │   │   ├── 3_lidar/           파트 2 장애물 회피 노드
    │   │   └── 8_custom_config/   파트 2 맵핑용 launch / SLAM 설정
    │   ├── behavior_trees/nav_to.xml
    │   ├── map/                   custom_map, narrow_map (.pgm/.yaml), final_map은 실물 맵핑 미완으로 없음
    │   └── rviz/final_config.rviz
    ├── firmware/esp32/            실제 시연 펌웨어 (motor_teleop, UART)
    ├── firmware/esp32_team_full/  팀 3-Task 펌웨어 (LiDAR·엔코더·모터, Wi-Fi UDP)
    └── scripts/                   arduino-ide, groot2, idfsh
```

### `final_project` 패키지
| 파일 | 설명 |
|---|---|
| `launch/full_navigation.launch.py` | 실제 로봇용 단일 명령. state_publisher + odom_dynamic_tf + nav_bringup_final + rviz2. `nav2_params.yaml`을 `RewrittenYaml`로 읽어 `robot_radius`만 PCB 로봇 값(0.15)으로 덮어씀. `slam:=True`면 맵핑 모드 |
| `launch/nav_bringup_final.launch.py` | Nav2 `bringup_launch.py` 기반. `params_file` 기본값을 `get_package_share_directory('final_project')`의 yaml로, BT 경로는 `bt_xml` 인자(기본 `~/robot_navigation/colcon_ws/behavior_trees/nav_to.xml`)를 `RewrittenYaml`로 넣어 yaml에 사용자 이름이 들어간 절대 경로가 없게 함 |
| `launch/pcb_robot_state_publisher.launch.py` | `urdf/pcb_robot.urdf`를 읽어 `robot_description`으로 넘김 → 정적 TF |
| `final_project/odom_dynamic_tf.py` | `/odom` 구독 → `odom → base_footprint` 동적 TF 방송. `use_current_time:=true`면 ESP32 시간 대신 PC 시간 사용 |
| `config/nav2_params.yaml` | 7.3 튜닝값 (Costmap). BT 경로는 launch가 덮어씀 |
| `urdf/pcb_robot.urdf` | 강사 제공 PCB 로봇 모델. 모든 joint fixed |
| `worlds/` | custom_world, narrow_world (보관용, 설치 안 함) |

### 기타
| 파일 | 설명 |
|---|---|
| `scripts/idfsh` | `env -i`로 ROS 환경 변수가 없는 깨끗한 셸을 열어 ESP-IDF v5.5.5만 활성화 (activate 스크립트 경로는 자동 탐색) |
| `scripts/groot2`, `scripts/arduino-ide` | `/opt`의 AppImage 실행 래퍼 |

---

## 11. 결과 요약과 시연 영상

| 파트 | 결과 | 영상 |
|---|---|---|
| 1 | 장애물 감지 → 넓은 쪽 회전 → 직진 반복 | [project1_drive.mp4](docs/videos/project1_drive.mp4) |
| 2 | 갇힘 없이 custom_world 맵핑, SLAM 파라미터로 지도 깨짐 해결 | [mapping.mp4](docs/videos/mapping.mp4) |
| 3 | narrow_world 2/4 → 4/4 | [narrow_after_tuning.mp4](docs/videos/narrow_after_tuning.mp4) |
| 4 | 초기 위치 오류: 원본 실패 → 수정 BT 성공 | [project2_modified.mp4](docs/videos/project2_modified.mp4) |
| 5 | UART 연결 + teleop 실물 구동 (맵핑·자율주행 미완) | [project5_teleop.mp4](docs/videos/project5_teleop.mp4) |

---

## 12. 기타 참고 사항
- `nav2_params.yaml` 하나로 시뮬레이션(burger)과 실제 로봇을 모두 쓰기 위해, 로봇마다 다른 `robot_radius`는 `full_navigation.launch.py`에서만 덮어쓴다.
- narrow_world에서 실험할 때 위치가 틀어지면(빨간 LiDAR 점이 벽과 안 겹침) 2D Pose Estimate를 다시 찍는다.
- 빌드는 반드시 `~/robot_navigation/colcon_ws`에서 한다. 홈에서 `colcon build`를 하면 다른 폴더의 같은 이름 패키지 때문에 실패한다.
- 실제 로봇과 PC의 `ROS_DOMAIN_ID`가 같아야 하고, 다른 팀과는 겹치면 안 된다.
