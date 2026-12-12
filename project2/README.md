# 프로젝트 #2

- 작성자: 202235006 곽우진
- 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo(gz sim), TurtleBot3 burger, Nav2(MPPI), Groot2 v1.10.0

## 개요

Nav2 기본 Behavior Tree(`navigate_to_pose_w_replanning_and_recovery.xml`)를 Groot2로 수정해 `nav_to.xml`을 만들었다. 목표는 **Localization 실패나 장애물 때문에 경로 계획이 실패했을 때, 상황에 맞는 회복 행동을 신속하게 수행해 위치를 다시 추정하고 경로를 재계획하여 자율주행을 재개하는 것**이다.

| 바꾼 것 | 원본 | 수정 |
|---|---|---|
| 최상위 재시도 횟수 | 6 | **8** |
| 회복 2단계 | 90° 회전 | **후진(ForceSuccess) → 360° 회전** (LocalRelocalize) |
| 회복 3단계 | 5초 대기 | **3초 대기** |
| 회복 4단계 | 30cm 후진 | **전역 재위치 추정 → 360° 회전 → 글로벌 코스트맵 비우기** (GlobalRelocalize) |

**결과:** **원본 BT는 재시도 6회를 모두 쓰고 26초 만에 실패**했고 **수정 BT는 회복 4단계에서 위치를 되찾아 49초 만에 목표에 도착**했다.

---

## 1. 이론적 배경

### 1.1 Behavior Tree
- 행동을 트리로 표현하고, 루트에서 **tick**을 내려보내 각 노드가 **SUCCESS / FAILURE / RUNNING**을 반환하는 구조이다.
- FSM은 상태가 늘수록 전이가 폭발적으로 증가하지만, BT는 노드를 추가해도 기존 로직에 미치는 영향이 적고 서브트리를 재사용할 수 있어 예외 처리가 많은 로봇 내비게이션에 적합하다.
- **Blackboard**: 노드끼리 데이터를 공유하는 메모리. 예: `ComputePathToPose`가 `{path}`에 쓰고 `FollowPath`가 읽는다.

### 1.2 이 프로젝트에서 사용한 노드

| 노드 | 종류 | 동작 |
|---|---|---|
| `Sequence` | Control | 왼쪽부터 실행, 하나라도 FAILURE면 멈추고 FAILURE (AND) |
| `Fallback` | Control | 왼쪽부터 실행, 하나라도 SUCCESS면 멈추고 SUCCESS (OR) |
| `PipelineSequence` | Control | 앞 단계가 다시 RUNNING이 되어도 진행 중인 뒤 단계를 멈추지 않음. 1Hz 경로 재계산(앞)과 경로 추종(뒤)을 동시에 유지 |
| `ReactiveFallback` | Control | 매 tick 첫 자식부터 다시 검사. 회복 중에도 새 목표(`GoalUpdated`)가 들어오면 즉시 반응 |
| `RecoveryNode` | Control | 자식 2개(메인/회복). 메인 실패 → 회복 → 메인 재시도. 성공 = 메인 성공, 실패 = 재시도 횟수 초과 **또는 회복 자체가 실패** |
| `RoundRobin` | Control | 결과와 상관없이 다음 tick에는 다음 자식을 실행. 회복 행동을 돌아가며 하나씩 시도 |
| `RateController` | Decorator | 지정 주기(1Hz)로만 자식 실행 |
| `ForceSuccess` | Decorator | 자식 결과와 상관없이 SUCCESS 반환 |
| `Spin` / `BackUp` / `Wait` | Action | behavior_server의 회복 행동 (회전 / 후진 / 대기) |
| `ClearEntireCostmap` | Action | 로컬 또는 글로벌 코스트맵 초기화 |
| `ReinitializeGlobalLocalization` | Action | AMCL의 `reinitialize_global_localization` 서비스 호출 → **파티클을 지도 전체에 균일하게 다시 뿌림** |

### 1.3 AMCL과 회복 행동의 관계
- AMCL은 파티클 필터로 위치를 추정한다. 각 파티클 위치에서 예상되는 LiDAR 스캔과 실제 스캔을 비교해 가중치를 갱신하고 리샘플링한다.
- AMCL은 로봇이 일정 거리(기본 0.25m)나 각도(기본 0.2rad)를 움직여야 필터를 갱신한다. 따라서 **제자리 회전은 이동 없이 주변 전체를 스캔하면서 갱신 횟수를 늘리는 회복 행동**이다. 90°는 약 8번, 360°는 약 31번 갱신된다.
- **파티클 다양성 저하**: 리샘플링이 반복되면 파티클이 한곳에 몰려, 틀린 위치를 정답으로 확신하고 회복하지 못한다. 해결 방법 중 하나가 **새 파티클을 넓게 다시 뿌리는 것**이며, `ReinitializeGlobalLocalization`이 이 역할을 한다.
- 위치 추정이 틀리면 LiDAR 장애물이 틀린 위치 기준으로 코스트맵에 찍혀 경로가 막힌다. 이때 코스트맵을 비워도 **다시 잘못 찍히므로**, 위치를 먼저 바로잡아야 경로 재계획이 성공한다.

---

## 2. 원본 Behavior Tree 해석

![original BT](docs/bt_original.png)

```
RecoveryNode (number_of_retries=6)  NavigateRecovery
├─ [메인] PipelineSequence  NavigateWithReplanning
│   ├─ ControllerSelector → FollowPath (controller_server, MPPI)
│   ├─ PlannerSelector    → GridBased  (planner_server, NavFn)
│   ├─ RateController(1Hz)
│   │   └─ RecoveryNode(1): ComputePathToPose  /  [WouldAPlannerRecoveryHelp → 글로벌 코스트맵 비우기]
│   └─ RecoveryNode(1): FollowPath  /  [WouldAControllerRecoveryHelp → 로컬 코스트맵 비우기]
└─ [회복] Sequence
    ├─ Fallback: WouldAControllerRecoveryHelp / WouldAPlannerRecoveryHelp
    └─ ReactiveFallback  RecoveryFallback
        ├─ GoalUpdated
        └─ RoundRobin  RecoveryActions
            ├─ Sequence: 로컬 → 글로벌 코스트맵 비우기
            ├─ Spin (1.57 rad = 90°)
            ├─ Wait (5초)
            └─ BackUp (0.30m, 0.15m/s)
```

- **메인(왼쪽)**: 1초마다 경로를 다시 계산하면서 경로를 따라간다. `RateController`의 대기 중과 `FollowPath`의 주행 중이 모두 RUNNING이므로 `PipelineSequence`로 묶어 재계산 중에도 주행이 끊기지 않게 한다.
- **작은 회복**: 경로 계산이 실패하면 글로벌 코스트맵을, 경로 추종이 실패하면 로컬 코스트맵을 비우고 한 번 재시도한다.
- **큰 회복(오른쪽)**: 그래도 실패하면 `RoundRobin`이 실패할 때마다 회복 행동을 하나씩 돌아가며 실행한다. 회복 중 새 목표가 들어오면 `GoalUpdated`로 즉시 중단한다.
- **최상위 RecoveryNode**: 큰 회복을 6번 해도 실패하면 내비게이션을 포기(abort)한다.

**원본의 한계**
1. 회전이 90°뿐이라 위치를 크게 잃었을 때 주변을 충분히 보지 못한다.
2. RoundRobin은 한 번에 하나만 실행해서, "공간 확보 + 주변 스캔"이 함께 필요한 상황에 대응이 느리다.
3. 파티클이 틀린 곳에 몰리면 다시 넓게 퍼뜨리는 회복이 없다.
4. 위치가 틀린 상태에서는 코스트맵 비우기가 효과가 없다.

---

## 3. 수정 Behavior Tree 설계

![modified BT](docs/bt_modified.png)

![modified RoundRobin](docs/bt_modified_recovery.png)

```
RecoveryNode (number_of_retries=8)  NavigateRecovery        ← 6 → 8
├─ [메인] (원본과 동일)
└─ [회복] Sequence
    ├─ Fallback: WouldAControllerRecoveryHelp / WouldAPlannerRecoveryHelp
    └─ ReactiveFallback  RecoveryFallback
        ├─ GoalUpdated
        └─ RoundRobin  RecoveryActions
            ├─ ① Sequence  ClearingActions        로컬 → 글로벌 코스트맵 비우기 (유지)
            ├─ ② Sequence  LocalRelocalize        ← 신규
            │     ├─ ForceSuccess ─ BackUp (0.30m, 0.15m/s)
            │     └─ Spin (6.28 rad = 360°, time_allowance 15s)
            ├─ ③ Wait (3초)                        ← 5초 → 3초
            └─ ④ Sequence  GlobalRelocalize       ← 신규
                  ├─ ReinitializeGlobalLocalization
                  ├─ Spin (6.28 rad, time_allowance 15s)
                  └─ ClearEntireCostmap (global)
```

### 3.1 바꾼 내용과 이유

| # | 변경 | 이유 |
|---|---|---|
| 1 | 재시도 6 → **8** | 회복 기회를 늘려 성공률을 높인다. 대신 정말 도달할 수 없는 목표에서는 포기가 늦어지는 트레이드오프가 있다 |
| 2 | **LocalRelocalize**: 후진 → 360° 회전 | 벽에 붙은 채로 회전하면 충돌 검사로 회전이 실패할 수 있어 **먼저 30cm 후진해 공간을 확보**한다. 이어서 **360° 회전**으로 LiDAR가 주변 전체를 보게 해 AMCL 갱신 횟수를 늘린다. 두 행동을 Sequence로 묶어 한 번의 회복에서 함께 수행한다 |
| 3 | 후진을 **ForceSuccess**로 감쌈 | 뒤에 장애물이 있으면 BackUp이 실패하고, Sequence는 거기서 멈춘다. 또 RecoveryNode는 회복 자체가 실패하면 내비게이션 전체를 포기한다. 후진이 실패해도 회전은 수행하도록 했다 |
| 4 | 대기 5초 → **3초** | 과제 목표가 "신속한" 복구이다. 사람처럼 움직이는 장애물이 지나갈 시간은 남기되 회복 한 사이클 시간을 줄였다 |
| 5 | **GlobalRelocalize**: 전역 재위치 추정 → 360° 회전 → 글로벌 코스트맵 비우기 | 위치를 크게 잃으면 파티클이 틀린 곳에 몰려 있어 회전만으로는 회복되지 않는다. **파티클을 지도 전체에 다시 뿌리고** 회전하며 스캔과 지도를 비교해 실제 위치로 수렴시킨다. 마지막으로 틀린 위치일 때 찍힌 가짜 장애물을 지운다. 위치가 거의 맞는 상황에서 쓰면 오히려 위치 정보를 버리게 되므로, **가벼운 회복이 모두 실패한 뒤 마지막 순서**에 두었다 |

### 3.2 수정 BT 해석 (실패했을 때의 흐름)
1. 경로 계산/추종이 실패하면 먼저 해당 코스트맵만 비우고 한 번 재시도한다(원본과 동일).
2. 그래도 실패하면 큰 회복으로 넘어가 `RoundRobin`이 한 번에 하나씩 실행한다.
   - 1회차: 코스트맵 비우기 → 센서 노이즈로 생긴 일시적인 장애물 제거
   - 2회차: 후진 + 360° 회전 → 위치 오차가 작을 때 AMCL이 수렴
   - 3회차: 3초 대기 → 동적 장애물이 지나갈 시간
   - 4회차: 전역 재위치 추정 + 360° 회전 + 코스트맵 비우기 → 위치를 완전히 잃었을 때 다시 찾기
3. 회복이 끝날 때마다 메인으로 돌아가 경로를 다시 계산하고, 성공하면 주행을 재개한다.
4. 8번까지 시도해도 실패하면 내비게이션을 포기한다.

---

## 4. 파일 구조

```
project2/
├── README.md                                       # 이 문서
├── docs/                                           # 스크린샷, 시연 영상
│   ├── bt_original.png
│   ├── bt_modified.png
│   ├── bt_modified_recovery.png
│   ├── project2_original.mp4
│   └── project2_modified.mp4
└── 11_bt/                                          # ROS 2 패키지 (colcon_ws/src에 복사해서 사용)
    ├── behavior_trees/
    │   ├── original/                               # /opt에서 복사한 원본 (수정하지 않음, 복구용)
    │   │   ├── nav2_tree_nodes.xml
    │   │   ├── navigate_to_pose_w_replanning_and_recovery.xml
    │   │   └── navigate_through_poses_w_replanning_and_recovery.xml
    │   └── edit/
    │       ├── nav2_tree_nodes.xml                 # Groot2 노드 팔레트
    │       ├── nav_to.xml                          # ★ 수정한 BT
    │       └── nav_thru.xml                        # 수정하지 않음
    ├── config/
    │   └── nav2_params.yaml                        # 10_costmap에서 복사 + BT 경로 2줄 추가
    ├── launch/
    │   └── nav_bringup_bt.launch.py                # 10_costmap에서 복사, 11_bt의 yaml을 읽도록 수정
    ├── resource/11_bt
    ├── package.xml
    ├── setup.cfg
    └── setup.py
```

| 파일 | 원본 위치 | 설명 |
|---|---|---|
| `original/nav2_tree_nodes.xml` | `/opt/ros/jazzy/share/nav2_behavior_tree/` | Nav2 BT 노드 목록. Groot2에서 **먼저** 열어야 Nav2 노드가 인식된다 |
| `original/navigate_to_pose_w_replanning_and_recovery.xml` | `/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/` | Nav2 기본 BT (목표 1개) |
| `original/navigate_through_poses_w_replanning_and_recovery.xml` | 위와 같음 | Nav2 기본 BT (경유지 여러 개) |
| `edit/nav_to.xml` | 위 원본을 복사·이름 변경 | **Groot2로 수정한 BT.** Groot2가 저장할 때 붙이는 `<TreeNodesModel>` 부분은 Nav2가 무시한다 |
| `edit/nav_thru.xml` | 위 원본을 복사·이름 변경 | 수정하지 않음 |

### 4.1 `config/nav2_params.yaml`
`10_costmap/config/nav2_params.yaml`을 복사해 아래만 바꿨다.

**① BT 경로 2줄 추가 (수업가이드 42번)** — `bt_navigator` 아래, `navigators:`와 같은 들여쓰기(공백 4칸)
```yaml
bt_navigator:
  ros__parameters:
    ...
    navigators: ["navigate_to_pose", "navigate_through_poses"]
    navigate_to_pose:
      plugin: "nav2_bt_navigator::NavigateToPoseNavigator"
    navigate_through_poses:
      plugin: "nav2_bt_navigator::NavigateThroughPosesNavigator"
    default_nav_to_pose_bt_xml: "/home/<사용자>/robot_navigation/colcon_ws/src/11_bt/behavior_trees/edit//nav_to.xml"
    default_nav_through_poses_bt_xml: "/home/<사용자>/robot_navigation/colcon_ws/src/11_bt/behavior_trees/edit//nav_thru.xml"
```
- `bt_navigator`가 Nav2 기본 BT 대신 내 `nav_to.xml`을 실행하게 한다.
- YAML 안에서는 `$HOME`이 풀리지 않을 수 있어 **절대 경로**로 적었다. 다른 컴퓨터에서는 실행 방법 6.2의 `sed` 명령으로 사용자 이름을 바꾼다. (`//`는 Linux에서 `/`와 같게 처리된다)
- 경로가 `install`이 아니라 `src`를 가리키므로, **XML을 수정한 뒤 다시 빌드하지 않아도** Nav2를 다시 실행하면 반영된다.

**② 글로벌 코스트맵 `robot_radius` 0.5 → 0.22**
- 10_costmap 수업 중 "반지름을 키워 보기" 실험값(0.5)이 남아 있어 custom_world의 통로가 막혔다. 기본값 0.22로 되돌려 BT 테스트가 코스트맵 설정의 영향을 받지 않게 했다.

나머지(AMCL, MPPI, 로컬 코스트맵, behavior_server 등)는 10_costmap과 같다.

### 4.2 `launch/nav_bringup_bt.launch.py`
`/opt/ros/jazzy/share/nav2_bringup/launch/bringup_launch.py` → `10_costmap` → `11_bt`로 복사한 파일이다. Nav2 전체(map_server, AMCL, planner, controller, behavior_server, bt_navigator 등)를 한 번에 실행한다.

| 줄 | 코드 | 설명 |
|---|---|---|
| 37 | `bringup_dir = get_package_share_directory('nav2_bringup')` | 그대로 둠. 안에서 `localization_launch.py`, `navigation_launch.py`를 **원본 nav2_bringup에서** 불러올 때 사용 |
| 38 | `bringup_dir2 = get_package_share_directory('11_bt')` | 추가(10_costmap → 11_bt로 변경). 내 패키지의 share 경로 |
| 117 | `default_value=os.path.join(bringup_dir2, 'config', 'nav2_params.yaml')` | `params_file` 기본값을 **11_bt의 yaml**로 지정 → 그 안의 BT 경로 2줄 때문에 내 `nav_to.xml`이 실행됨 |

주요 실행 인자: `map`(지도 yaml), `use_sim_time`(Gazebo 시간 사용), `autostart`(Lifecycle 노드를 자동으로 configure → activate), `params_file`(생략 시 117번 줄 기본값).

### 4.3 `setup.py`
빌드할 때 launch, config, BT 파일이 `install/11_bt/share/11_bt/`로 복사되도록 `data_files`에 등록했다. `get_package_share_directory('11_bt')`는 이 install 경로를 가리킨다.
```python
from glob import glob
...
('share/' + package_name, ['package.xml']),
('share/' + package_name + '/launch', glob('launch/*.launch.py')),
('share/' + package_name + '/config', glob('config/*.yaml')),
('share/' + package_name + '/behavior_trees/original', glob('behavior_trees/original/*.xml')),
('share/' + package_name + '/behavior_trees/edit', glob('behavior_trees/edit/*.xml')),
```

---

## 5. 의존성

| 구분 | 내용 |
|---|---|
| apt | `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`, `ros-jazzy-turtlebot3-gazebo`, `ros-jazzy-ros-gz` |
| 같은 워크스페이스 패키지 | `6_gazebo` (`custom_world.world`, 레포 `late_261205_202235006/6_gazebo`), `9_navigation` (Gazebo 월드·로봇 실행, `/cmd_vel` 브리지 타입 `Twist`, 레포 `261206_202235006/9_navigation`) |
| 지도 | `custom_world.yaml`, `custom_world.pgm` (레포 `261206_202235006/`) → `~/robot_navigation/colcon_ws/map/`에 복사 |
| 도구 | Groot2 v1.10.0 (BT 편집, 수업가이드 부록 E) |

---

## 6. 실행 방법

### 6.1 다운로드 및 워크스페이스로 복사
`11_bt`는 `project2/`에 있고, 실행에 필요한 `6_gazebo`, `9_navigation`, 지도는 이전 주차 폴더에 있는 것을 그대로 사용한다.
```bash
git clone https://github.com/rhkrdnwls/Robotics-202235006.git ~/bootcamp/Robotics-202235006
R=~/bootcamp/Robotics-202235006
WS=~/robot_navigation/colcon_ws
mkdir -p $WS/src $WS/map
cp -r $R/project2/11_bt $WS/src/
cp -r $R/late_261205_202235006/6_gazebo $WS/src/
cp -r $R/261206_202235006/9_navigation $WS/src/
cp $R/261206_202235006/custom_world.yaml $R/261206_202235006/custom_world.pgm $WS/map/
```
> 이미 워크스페이스에 `6_gazebo`, `9_navigation`, 지도가 있다면 `11_bt`만 복사하면 된다.

### 6.2 BT 경로를 내 컴퓨터 사용자로 변경
```bash
sed -i "s#/home/[^/]*/robot_navigation#$HOME/robot_navigation#g" $WS/src/11_bt/config/nav2_params.yaml
grep -n "bt_xml" $WS/src/11_bt/config/nav2_params.yaml
```

### 6.3 빌드
```bash
cd $WS
colcon build --packages-select 6_gazebo 9_navigation 11_bt
source install/setup.bash
```

### 6.4 실행 (터미널 3개)
```bash
# 터미널 1: Gazebo custom_world + TurtleBot3
ros2 launch 9_navigation my_nav_world.launch.py

# 터미널 2: RViz2
rviz2

# 터미널 3: Nav2 + 수정한 BT
ros2 launch 11_bt nav_bringup_bt.launch.py \
  map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml \
  use_sim_time:=true autostart:=true
```
- RViz: Fixed Frame `map`, Add → Map(`/map`), Map(`/global_costmap/costmap`, Color Scheme `costmap`), Path(`/plan`), LaserScan(`/scan`), ParticleCloud(`/particle_cloud`, **Durability Policy `Volatile`** — Transient Local이면 AMCL과 QoS가 맞지 않아 파티클이 표시되지 않음)
- 내 BT가 적용됐는지 확인: `ros2 param get /bt_navigator default_nav_to_pose_bt_xml`

### 6.5 실패 상황 재현
1. **2D Pose Estimate**를 실제 로봇 위치(지도 원점)에서 약 3m 떨어진 곳에 방향도 틀리게 찍는다.
2. **2D Goal Pose**로 목표를 찍는다.
3. 터미널 3 로그와 RViz의 ParticleCloud로 회복 과정을 확인한다.

### 6.6 원본 BT와 비교할 때
```bash
cd $WS
sed -i 's#behavior_trees/edit//nav_to.xml#behavior_trees/original/navigate_to_pose_w_replanning_and_recovery.xml#' src/11_bt/config/nav2_params.yaml
colcon build --packages-select 11_bt && source install/setup.bash
# 비교가 끝나면 되돌리기
sed -i 's#behavior_trees/original/navigate_to_pose_w_replanning_and_recovery.xml#behavior_trees/edit//nav_to.xml#' src/11_bt/config/nav2_params.yaml
colcon build --packages-select 11_bt && source install/setup.bash
```

---

## 7. 테스트 결과

### 7.1 시나리오: 초기 위치를 크게 틀리게 설정
실제 로봇은 지도 원점에서 +x 방향을 보고 있다. 같은 위치에서 Gazebo를 다시 시작한 뒤 원본 BT와 수정 BT를 각각 실행했다.

| | 원본 BT | 수정 BT |
|---|---|---|
| 초기 위치(입력) | (2.02, −1.94), 98° → 약 2.8m 오차 | (2.19, −1.93), 108° → 약 2.9m 오차 |
| 목표 | (−1.85, 0.57) | (−1.81, 0.51) |
| 결과 | 실패 | 성공 |
| 걸린 시간 | 시작 후 25초에 포기 | 시작 후 49초에 도착 |
| 큰 회복 횟수 | 6회 (재시도 모두 사용) | 4회 (8회 중) |
| 위치 회복 | 회복 내내 추정 위치가 (−0.3, 0.5) 근처에 머묾 | 전역 재위치 추정 후 7초 만에 수렴, 바로 경로 계산 성공 |


### 7.4 시연 영상
- 원본 BT: [docs/project2_original.mp4](docs/project2_original.mp4)
- 수정 BT: [docs/project2_modified.mp4](docs/project2_modified.mp4)

---

## 8. 결과 분석

- **코스트맵 비우기만으로는 회복되지 않았다.** 두 BT 모두 비운 직후 다시 경로 계산에 실패했다. 위치가 틀린 상태에서는 LiDAR 장애물이 틀린 위치에 다시 찍히기 때문이다.
- **90° 회전(원본)과 후진 + 360° 회전(수정 2회차) 모두 이번 상황에서는 부족했다.** 오차가 약 3m라 파티클이 실제 위치 근처에 거의 없었고, 회전으로 갱신해도 틀린 근처에서만 위치를 찾았다.
- **결정적인 차이는 전역 재위치 추정(수정 4회차)이었다.** 파티클을 지도 전체에 다시 뿌리고 360° 회전하자 스캔과 지도가 맞는 실제 위치로 7초 만에 수렴했고, 곧바로 경로 계산이 성공했다. 3주차에 배운 파티클 다양성 저하 문제를 새 파티클을 뿌리는 방식으로 해결한 것이다.
- 원본은 같은 종류의 회복(비우기, 90° 회전)을 반복하다 재시도 6회를 다 썼다. 수정본은 회복을 **가벼운 것 → 무거운 것** 순서로 배치하고 재시도에 여유(8회)를 두어 4회 만에 회복했다.
- 수정본이 시간이 더 걸린 것은 실패하지 않고 끝까지 회복·주행했기 때문이다. 회복 시작(9.2s)부터 경로 재계산 성공(31.3s)까지는 약 22초였다.

### 8.1 한계와 보완할 점
- 테스트는 "초기 위치 오류" 시나리오를 원본·수정 각 1회 비교했다. 반복 횟수를 늘려 성공률로 비교하면 더 신뢰할 수 있다.
- 경로 위 장애물 추가, 주행 중 로봇 이동(Kidnapped Robot) 시나리오도 같은 방식으로 비교해 볼 수 있다.
- `ReinitializeGlobalLocalization`은 지도 전체에서 위치를 다시 찾으므로 **대칭 구조의 지도**에서는 비슷한 다른 장소로 수렴할 위험이 있다. custom_world는 비대칭으로 만들어 이 문제가 적다.
- 위치 오차가 작은 상황에서는 2회차(후진 + 360°)에서 회복될 것으로 예상되지만, 360° 회전은 약 7초가 걸려 원본의 90° 회전보다 느리다. 오차 크기에 따라 회전 각도를 다르게 하는 조건 노드를 추가하면 더 빠르게 만들 수 있다.
- 재시도 횟수를 늘린 만큼, 정말 도달할 수 없는 목표에서는 포기가 늦어진다.