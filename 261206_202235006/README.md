## 프로젝트 개요
- 실습 기간: 2026.12.05(토) ~ 2026.12.06(일)
- 작성자: 202235006 곽우진

| 패키지 | 날짜 | 한 줄 요약 |
|---|---|---|
| `5_slam` | 12/05 | Gazebo + SLAM + RViz + 주행 노드를 launch 하나로 실행, 고속 주행 실험(`random_motion`) |
| `6_gazebo` | 12/05 | 비대칭 장애물을 배치한 커스텀 월드(`custom_world.world`) |
| `7_sensor_fusion` | 12/05 | 바퀴 오도메트리 + IMU를 EKF로 융합한 뒤 SLAM (수업 기록용) |
| `8_custom_config` | 12/05 | `/opt`의 로봇 모델, SLAM 설정, bridge 설정을 내 패키지로 복사해 관리 |
| `9_navigation` | 12/06 | Nav2용 월드·로봇 실행 (`/cmd_vel` 타입을 `Twist`로 수정) |
| `10_costmap` | 12/06 | Nav2 bringup과 `nav2_params.yaml`을 내 패키지로 가져와 코스트맵 파라미터 튜닝 |

---

# Part 1. 이론적 배경 (12/05, 1일차)

## 1. SLAM 복습

### 1.1 닭이 먼저냐 달걀이 먼저냐
- **위치를 알려면 지도가 필요하다.** 오도메트리만으로는 노이즈와 누적 오차 때문에 실제 위치와 달라진다. 지금 LiDAR에 보이는 모습과 "그 위치라면 지도에서 보여야 할 모습"을 비교해야 위치를 고칠 수 있다.
- **지도를 그리려면 위치가 필요하다.** 내 위치를 정확히 알아야 보이는 것을 지도의 올바른 자리에 그릴 수 있다.
- SLAM(Simultaneous Localization and Mapping)은 이 둘을 **한 틱 안에서 번갈아 조금씩 고쳐 가며** 함께 푼다. 한 틱 안에 끝내지 못하고 나중에 모아서 처리하면 SLAM이 아니라 Reconstruction이다.

### 1.2 Online / Offline, Sync / Async

| 구분 | 의미 |
|---|---|
| Online | 실시간으로 SLAM |
| Offline | 데이터를 저장해 두었다가 나중에 처리 |
| Sync | 들어온 스캔을 빠짐없이 순서대로 처리 (밀리면 지연) |
| Async | 처리할 여유가 있을 때 최신 스캔을 처리 (실시간성 우선) |


## 2. Localization 복습

### 2.1 결정론적 vs 확률적
- 칼만 필터는 위치를 **하나만** 예측한다(가우시안 가정).
- 파티클 필터는 **여러 위치 후보(파티클)**를 동시에 유지하는 몬테카를로 방법이다. 대칭 구조처럼 후보가 여러 개인 상황에 유리하다.

### 2.2 파티클 필터 4단계

| 단계 | 내용 |
|---|---|
| 1. 초기화 | 파티클을 뿌리고 가중치를 모두 1/N으로 둔다 |
| 2. 예측 | 로봇이 움직인 만큼 파티클을 움직이고 노이즈를 더한다 |
| 3. 업데이트 | 각 파티클 위치에서 예상되는 스캔과 실제 스캔을 비교해 가중치를 다시 계산하고, 합이 1이 되게 정규화한다 |
| 4. 리샘플링 | 가중치에 비례하는 확률로 중복을 허용해 다시 뽑는다 |

- 리샘플링을 반복하면 파티클이 한곳에 몰려 **다양성이 떨어지고**, 비슷하게 생긴 틀린 위치(로컬 미니마)에 갇힐 수 있다.
- **ESS (유효 샘플 수)** `ESS = 1 / Σwᵢ²` — 실제로 의미 있는 파티클이 몇 개인지를 나타낸다. 10개가 고르게 0.1이면 ESS = 10, 한 개에 몰리면 ESS = 1이다. ESS가 낮을 때만 리샘플링하는 것이 Adaptive 방식이다.
- 최종 위치는 가중치가 가장 큰 파티클(MAP, Maximum A Posteriori)로 정한다.
- **AMCL**은 파티클 수를 상황에 따라 조절하고(Adaptive) ESS가 낮을 때 리샘플링하는 Localization 알고리즘이다.

## 3. 점유 격자 지도 (Occupancy Grid Map)

### 3.1 개념
- 공간을 격자로 나누고 각 칸이 **차지되어 있는지(Occupied), 비었는지(Free), 모르는지(Unknown)**를 나타낸 지도이다.
- Unknown은 ① 아직 관측하지 못한 곳과 ② 계산은 했지만 확신이 서지 않는 곳(데이터 부족) 두 가지이다.
- 지도는 결국 배열이고, 배열 값을 색으로 그리면 이미지가 된다. 한 칸(픽셀)이 현실에서 몇 m인지가 `resolution`이다.

### 3.2 베이즈 정리로 칸의 확률 구하기

```
P(A | B) = P(B | A) × P(A) / P(B)
P(장애물 | hit) = P(hit|장애물)·P(장애물) / [ P(hit|장애물)·P(장애물) + P(hit|빈칸)·P(빈칸) ]
```

- 처음에는 모든 칸이 0.5(모름)이다.
- 센서 정확도 P(hit|장애물) = 0.8, 오작동 P(hit|빈칸) = 0.02로 계산하면 hit이 쌓일수록 0.5 → **0.976** → 0.9994 → 1로 수렴한다.
- 분모를 두 경우의 합으로 구할 수 있는 것은 두 경우가 **MECE**(서로 겹치지 않고, 합치면 모든 경우)이기 때문이다.

### 3.3 확률을 저장하는 방법

| 방법 | 범위 | 장점 | 단점 |
|---|---|---|---|
| 확률 그대로 | 0 ~ 1 | 원본 정보 보존 | 실수라 데이터가 크고, 작은 확률을 계속 곱하면 Underflow |
| Log Space | −∞ ~ 0 | 곱셈이 덧셈이 되어 빠르고 Underflow 방지 | 여전히 실수 |
| 정수 Scaling | 0 ~ 100 | 8비트로 충분, 연산 단순 | 정밀도 손실 (지도에는 문제 적음) |
| **Trinary** | 0 / 100 / −1 | 노이즈에 강하고 판별이 빠름 | 원래 확률 정보 유실 (디버깅 어려움) |

- Trinary는 `free_thresh`(0.196)보다 작으면 0, `occupied_thresh`(0.65)보다 크면 100, 그 사이는 −1로 분류한다. 지도에서 알고 싶은 것은 확률값이 아니라 **장애물/빈칸/모름 분류**이기 때문이다.
- −1을 담아야 하므로 `uint8`(0~255)이 아니라 **`int8`**(−128~127)을 쓴다.

### 3.4 지도 파일 (pgm + yaml)
- `.pgm`: 흑백 이미지 (흰색 = 빈칸, 검은색 = 장애물, 회색 = 모름)
- `.yaml`: 이미지를 지도로 읽는 설명서

| 항목 | 의미 |
|---|---|
| `resolution` | 1픽셀 = 몇 m (0.05) |
| `origin` | 이미지 **왼쪽 아래** 픽셀이 map 좌표계에서 어디인지 [x, y, yaw]. 오른쪽·위로 갈수록 x, y가 커진다 |
| `mode` | trinary |
| `occupied_thresh` / `free_thresh` | 0.65 / 0.196 |

## 4. SLAM의 전제, 사이클, 실패 원인

### 4.1 전제
1. 로봇은 순간이동 없이 연속적으로 움직인다.
2. 충전 스테이션처럼 항상 시작하는 자리

- 이 두 전제가 있어야 "시작점에서 얼마나 움직였나"(오도메트리)로 현재 위치를 **예측**할 수 있다.

### 4.2 Prediction-Update 사이클

| 단계 | 내용 | 주기 |
|---|---|---|
| 1. Odometry | LiDAR / Encoder / IMU | 빠름 (30Hz 이상) |
| 2. Pose Prediction | 움직인 만큼 위치 예측 | |
| 3. Scan-to-Map Optimization | 스캔을 지도와 대조 (계산이 비쌈) | 느림 (1~10Hz) |
| 4. Pose Update | 위치 보정 | |

- 보정(Update)이 없으면 불확실성(RViz의 원과 원뿔)이 계속 커진다.
- **지도는 Update 뒤에 그린다.** 예측만 한 위치에서 먼저 그리면 틀린 자리에 벽을 그리고, 다음 보정 때 그 틀린 지도와 대조하게 되어 오차를 잡지 못한다.

### 4.3 SLAM이 실패하는 원인

| 원인 | 이유 | 실습에서 확인한 방법 |
|---|---|---|
| 고속 주행 | 스캔 사이 이동량이 커져 대조가 어려워짐 | `5_slam/random_motion` |
| 고속 회전 | 회전 오차는 이동 오차보다 훨씬 크게 쌓임 | `5_slam/random_motion` |
| 센서 오차 | 측정값이 흔들려 대조 결과가 불안정 | LiDAR `stddev` 0.01 → 0.3 |
| 오도메트리 노이즈 | 바퀴 미끄러짐 → 예측이 틀림 | 벽 충돌 실험 |
| 대칭 구조 | 같은 모양의 장소를 구분하지 못함 | TurtleBot3 월드에서 초기 방향을 반대로 지정 |

## 5. SLAM의 Frontend / Backend

| | Frontend | Backend |
|---|---|---|
| 하는 일 | 센서 처리, Scan Matching(ICP)으로 **현재 위치 추정**, 그래프에 노드·엣지 추가 | 쌓인 그래프 전체를 보고 노드 위치를 옮겨 오차 최소화(**Optimization**), **Loop Closure** |
| 시야 | 지금 순간 | 지금까지 전체 |

- **Robot Factor Graph**: SLAM의 Localization과 Optimization 문제를 그래프로 표현한 모델
  - 노드(State): 로봇 포즈(위치 + 방향), 랜드마크
  - 엣지(Factor): 모션(포즈 → 다음 포즈), 관측(포즈 → 랜드마크)
- **Loop Closure**: 한 바퀴 돌아 예전에 와 본 곳을 알아보면("여기 와 본 적 있는데?") 현재 포즈와 예전 포즈를 잇는 엣지를 추가하고, 그동안 쌓인 오차를 한 번에 바로잡는다.

## 6. 센서 퓨전 (Sensor Fusion)

### 6.1 필요성
센서 값은 정답이 아니라 노이즈가 섞인 관측값이다. 오차의 종류가 다른 센서들이 서로 보완한다. 로봇이 벽에 막혔을 때를 예로 들면:

| 센서 | 판단 | 문제 |
|---|---|---|
| 인코더 | "바퀴가 도니까 전진 중" | 헛도는 바퀴를 이동으로 착각 |
| LiDAR | "벽이 나와 같이 움직인다" | 인코더 말을 믿고 엉뚱하게 해석 |
| IMU | "갑자기 멈췄다" | 멈춘 뒤에는 가속도가 0이 되어 "등속 이동"과 구분 못 함 |

### 6.2 칼만 필터 → EKF
- 칼만 필터는 **선형** 시스템만 다룬다. 로봇 움직임은 cos, sin이 들어간 **비선형**이다.
- EKF(Extended Kalman Filter)는 현재 위치 근처를 **미분으로 직선 근사**한 뒤 칼만 필터를 적용한다.
- `robot_localization`의 `ekf_node`를 사용했다.

### 6.3 `ekf.yaml` 설정과 이유

| 설정 | 값 | 이유 |
|---|---|---|
| `two_d_mode` | true | 평면 로봇이라 z, roll, pitch 무시 |
| `odom0_config` | 위치 X·Y, 선속도 X·Y만 사용 | 바퀴는 미끄러질 때 회전이 가장 많이 틀리므로 회전은 IMU에 맡김 |
| `imu0_config` | Z축 각속도(Vyaw), X축 가속도(Ax)만 사용 | 지자기 센서를 쓰지 않으므로 절대 각도 대신 회전 속도를 사용, Ax로 급정지 감지 |
| `imu0_remove_gravitational_acceleration` | true | 가속도계가 재는 중력 성분 제거 |
| `use_control` | false | 벽에 막혔는데 "전진" 명령을 믿고 전진 중이라고 착각하지 않도록 |
| `publish_tf` | true | EKF가 `odom → base_footprint` TF를 발행 |

- EKF가 TF를 발행하므로 Gazebo DiffDrive의 TF 발행은 꺼야 한다(중복 발행 방지).

### 6.4 EKF와 AMCL의 차이

| | EKF (센서 퓨전) | AMCL (Localization) |
|---|---|---|
| 하는 일 | 인코더·IMU를 합쳐 더 정확한 **오도메트리** | **지도**와 LiDAR를 비교해 지도 위 위치 추정 |
| 주기 | 빠름 | 느림 |
| TF | `odom → base_footprint` | `map → odom` |

## 7. SLAM 보정 주기 강화

센서 퓨전 대신, LiDAR가 더 자주 위치를 보정하도록 `mapper_params_online_async.yaml`을 수정했다.

| 파라미터 | 원본 | 수정 | 의미 |
|---|---|---|---|
| `minimum_time_interval` | 0.5 | **0.1** | 최적화 사이 최소 시간(초) |
| `minimum_travel_distance` | 0.5 | **0.05** | 이만큼(m) 이동하면 지도와 대조 |
| `minimum_travel_heading` | 0.5 | **0.05** | 이만큼(rad) 회전해도 대조 |

- 원래는 0.5m를 움직이거나 약 29°를 돌아야 대조했다. 값을 줄이면 계산량은 늘지만 오차가 커지기 전에 자주 바로잡는다.

## 8. `/opt` 파일을 직접 고치면 안 되는 이유와 `glob`
- `/opt/ros/jazzy/share/...`는 시스템에 설치된 패키지이다. 직접 고치면 ① **내 컴퓨터에서만** 바뀌어 다른 사람이 재현할 수 없고 ② `apt` 업데이트 한 번에 **덮어씌워진다.**
- 그래서 원본 위치를 파악한 뒤 **내 패키지로 복사하고, launch가 내 복사본을 바라보도록 경로를 수정**했다(`8_custom_config`).
- ROS 개발은 빈 파일에서 새로 짜는 것이 아니라, 있는 패키지를 읽고 해석해 내 목적에 맞게 고치는 것이다.
- `setup.py`의 `glob`은 와일드카드(`*`)로 파일 목록을 만든다. 파일이 많아도 한 줄로 쓸 수 있지만, 원치 않는 파일도 포함되고 **패턴이 틀리면 에러 없이 빈 목록**이 되어 디버깅이 어려워진다.

---

## 9. Navigation2 (Nav2)
- 지도 위에서 장애물을 피해 목적지까지 이동. 지도와 실시간 Localization이 필요하고, 정적·동적 장애물을 회피한다.
- 서버들이 **Action 통신**과 **Behavior Tree**로 동작한다. 내비게이션은 오래 걸리고, 진행 상황(Feedback)과 중간 취소가 필요해서 Topic·Service가 아니라 Action을 쓴다.

| 서버 | 역할 |
|---|---|
| `bt_navigator` | 전체 총괄. Behavior Tree XML을 읽어 아래 서버들을 언제 어떤 순서로 부를지 지휘 |
| `planner_server` | 글로벌 코스트맵으로 전체 경로(Global Path) 계획 |
| `controller_server` | 로컬 코스트맵으로 속도 명령(`/cmd_vel`) 계산 (MPPI) |
| `behavior_server` | 회복 행동 (Spin, BackUp, Wait 등) |

### 9.1 Lifecycle 노드

| 상태 | 의미 |
|---|---|
| Unconfigured | 막 켜져 메모리에 올라간 대기 상태 |
| Inactive | 설정 파일을 읽고 메모리를 할당받았지만 아직 일하지 않는 상태 |
| Active | 실제로 동작하는 상태 |
| Finalized | 자원을 반납하고 종료 직전인 상태 |

- 전이: `configure`(Unconfigured → Inactive), `activate`(→ Active), `deactivate`(→ Inactive), `cleanup`(→ Unconfigured), `shutdown`(→ Finalized), `destroy`
- 서로 의존하는 서버들을 **순서대로 안전하게** 켜고 끄기 위해 사용한다. `autostart:=True`는 configure와 activate를 자동으로 해 준다.

## 10. 계획 (Planning)

### 10.1 용어

| 용어 | 의미 |
|---|---|
| Global Planner | 시작점에서 목표점까지 전체 경로를 계산하는 모듈 |
| Global Path | Global Planner가 계산한 전체 경로 (웨이포인트의 나열) |
| Local Planner (Controller) | 현재 위치와 주변 환경을 보고 가까운 구간의 움직임을 계산·제어하는 모듈. 전역 경로를 따라가되 Local Path를 짠다 |
| Local Path | 현재 움직임을 제어하기 위한 가까운 구간의 경로 |

### 10.2 Costmap (비용 지도)
- 안전한 경로 계획을 위해 주변 환경을 2차원 격자로 수치화한 지도이다. Occupancy Grid는 장애물 여부만 나타내지만, Costmap은 **로봇 크기를 고려해 위험도를 0~255(1바이트, uint8)로** 나타낸다.

| 값 | 이름 | 의미 |
|---|---|---|
| 255 | NO_INFORMATION | 알 수 없는 영역. Global Planner는 기본적으로 지나가지 않으려 함 |
| 254 | LETHAL_OBSTACLE | 장애물 자체. 닿으면 무조건 충돌 |
| 253 | INSCRIBED_INFLATED_OBSTACLE | **내접 장애물 영역.** 장애물에서 로봇 반지름 이내. 플래너는 로봇을 점(중심)으로 보므로, 중심이 여기 오면 몸통이 충돌 |
| 252 ~ 1 | (팽창 영역) | 장애물에 가까울수록 높은 비용. 벽에서 떨어진 안전한 경로 유도 |
| 0 | FREE_SPACE | 자유 이동 영역 |

| 레이어 | 판단 근거 | 내용 |
|---|---|---|
| Static Layer | 지도 | SLAM으로 만든 고정 장애물 |
| Obstacle / Voxel Layer | 센서 | 실시간 장애물 marking(추가) / clearing(삭제). Obstacle은 글로벌, Voxel(3D)은 로컬 |
| Inflation Layer | 위 레이어 결과 | 253과 252~1 영역을 칠함 |

| 파라미터 | 의미 | 크게 하면 | 작게 하면 |
|---|---|---|---|
| `robot_radius` | 로봇 반지름 (253 영역 폭) | 안전하지만 좁은 통로 통과 불가 | 좁은 곳 통과, 대신 아슬아슬 |
| `inflation_radius` | 팽창 영역이 끝나는 거리 | 벽에서 멀리, 지나치면 지도 전체가 고비용 | 벽에 붙어 다님 |
| `cost_scaling_factor` | 팽창 비용이 줄어드는 속도 | 비용이 빨리 줄어 벽 가까이 감 | 넓게 퍼짐 |


### 10.3 Global Planner: Dijkstra와 A*

| | Dijkstra | A* |
|---|---|---|
| 평가 함수 | f(n) = g(n) | f(n) = g(n) + h(n) |
| 방향성 | 없음 (출발지부터 모든 격자 탐색, BFS) | 목적지 방향 위주 탐색 |
| 장점 | 최적 경로 보장 | 빠른 속도, 적은 연산량·메모리 |
| 단점 | 연산량, 메모리 | 비교적 덜 최적화된 경로 |


### 10.4 Frontier Exploration
1. 프론티어 후보 생성: 아는 빈칸(Free) 주변의 모르는 칸(Unknown)
2. 후보 중 목표 선택: 거리, 예상 비용, 새로 탐색할 영역의 크기
3. 해당 목표로 Global Path 계획
4. Local Planner로 이동 → 지도가 넓어지면 반복

### 10.5 Local Planner

**Lookahead (Pure Pursuit)**
- 경로 위에서 가장 가까운 점을 찾고, Lookahead 거리만큼 앞의 점을 향해 원호로 회전한다.


## 11. Decision Making: FSM과 Behavior Tree

| | FSM | Behavior Tree |
|---|---|---|
| 구조 | 상태 + 전이 | 트리 (노드) |
| 확장 | 상태가 늘면 전이가 폭발적으로 증가 | 노드 추가·변경이 기존 로직에 주는 영향이 적음 |
| 예외 처리 | 복잡 | 구조적으로 관리 |

- 용어: root, branch, leaf, parent/child, sibling, **Blackboard**(노드 간 메모리 공유), **Tick**(루트부터 한 번 평가), 반환값 SUCCESS / FAILURE / RUNNING
- 실행 노드(Leaf): Action, Condition
- 제어 노드: Decorator(Inverter, Repeater, Timeout 등, 자식 1개), Composite(자식 여러 개)



# Part 3. 파일 구조와 설명

## 13. 파일 구조

```
Robotics-202235006/
├── 261205_202235006/
│   ├── 5_slam/
│   │   ├── 5_slam/random_motion.py
│   │   ├── launch/my_slam.launch.py
│   │   ├── package.xml, setup.py, setup.cfg, resource/5_slam
│   ├── 6_gazebo/
│   │   ├── launch/my_world.launch.py
│   │   ├── worlds/custom_world.world
│   │   ├── package.xml, setup.py, setup.cfg, resource/6_gazebo
│   ├── 7_sensor_fusion/
│   │   ├── config/ekf.yaml
│   │   ├── launch/sensor_fusion_slam.launch.py
│   │   ├── package.xml, setup.py, setup.cfg, resource/7_sensor_fusion
│   ├── 8_custom_config/
│   │   ├── launch/
│   │   │   ├── custom_slam.launch.py
│   │   │   ├── my_world_edit.launch.py
│   │   │   ├── spawn_my_burger.launch.py
│   │   │   └── online_async_custom.launch.py
│   │   ├── config/
│   │   │   ├── mapper_params_online_async.yaml
│   │   │   ├── turtlebot3_burger_bridge.yaml
│   │   │   └── ekf.yaml
│   │   ├── models/turtlebot3_burger/ (model.sdf, model-1_4.sdf, model.config)
│   │   ├── package.xml, setup.py, setup.cfg, resource/8_custom_config
│   └── map/ (world_map.pgm/.yaml, custom_world.pgm/.yaml)
└── 261206_202235006/
    ├── README.md
    ├── 9_navigation/
    │   ├── launch/my_nav_world.launch.py
    │   ├── launch/spawn_my_burger_edit.launch.py
    │   ├── config/turtlebot3_burger_bridge.yaml
    │   ├── models/turtlebot3_burger/
    │   ├── package.xml, setup.py, setup.cfg, resource/9_navigation
    ├── 10_costmap/
    │   ├── launch/nav_bringup_costmap.launch.py
    │   ├── config/nav2_params.yaml
    │   ├── package.xml, setup.py, setup.cfg, resource/10_costmap
    ├── custom_world.pgm/.yaml, world_map.pgm/.yaml
    └── firstattempt.rviz, globalcostmapaddlocalcostmap.rviz, globalcostmapaddpath.rviz
```

## 14. 파일 설명

### 14.1 `5_slam`

| 파일 | 설명 |
|---|---|
| `5_slam/random_motion.py` | 0.2초마다 전진 0.3 m/s + 무작위 회전 속도(−2.5 ~ 1.8 rad/s)를 `/cmd_vel`(`TwistStamped`)로 발행. 고속 주행·회전 시 SLAM이 망가지는 것을 확인하는 강사님 샘플 코드 |
| `launch/my_slam.launch.py` | ① `TURTLEBOT3_MODEL=burger` ② `turtlebot3_gazebo/turtlebot3_world.launch.py` ③ `slam_toolbox/online_async_launch.py` ④ `rviz2 -d ~/.rviz2/firstattempt.rviz` ⑤ 새 터미널에서 `ros2 run 3_lidar simple_recovery_oa` (3주차 탈출 기제 주행 노드) |
| `setup.py` | launch 파일 설치(`data_files`), `random_motion` 실행 이름 등록(`entry_points`) |

### 14.2 `6_gazebo`

| 파일 | 설명 |
|---|---|
| `worlds/custom_world.world` | 강사님이 제공한 SDF 월드. DQN 경기장 안에 상자, 비스듬한 벽, 원기둥, 누운 원기둥 등 장애물 8개를 **비대칭**으로 배치 |
| `launch/my_world.launch.py` | `turtlebot3_world.launch.py`를 복사해 **월드 경로만** `6_gazebo/worlds/custom_world.world`로 수정. 로봇 시작 위치 (-2.0, -0.5) |

### 14.3 `7_sensor_fusion`

| 파일 | 설명 |
|---|---|
| `config/ekf.yaml` | `robot_localization/params/ekf.yaml`을 복사해 내용을 수업 설정으로 교체 (6.3절) |
| `launch/sensor_fusion_slam.launch.py` | `5_slam`의 launch에 EKF 노드(`ekf_filter_node`)를 Gazebo 다음, SLAM 앞에 추가 |

- 이 패키지는 `/opt`의 model.sdf(IMU 플러그인 추가, DiffDrive TF 끄기)와 bridge(`tf` 주석)를 수정한 상태에서만 의도대로 동작한다. 수업에서도 결과가 좋지 않아 **실습 기록**으로 남겼다(16.2절).

### 14.4 `8_custom_config`

| 파일 | 원본 | 역할 |
|---|---|---|
| `launch/custom_slam.launch.py` | `5_slam/launch/my_slam.launch.py` | 전체 실행 묶음. 월드와 SLAM을 **내 패키지의 launch**로 부름 |
| `launch/my_world_edit.launch.py` | `6_gazebo/launch/my_world.launch.py` | 커스텀 월드 실행. `launch_file_dir2`를 추가해 로봇 생성을 **내 spawn**으로 |
| `launch/spawn_my_burger.launch.py` | `turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py` | 모델 경로를 **내 패키지의 `models/turtlebot3_burger/model.sdf`**로, bridge 경로를 **내 `config/`**로 |
| `launch/online_async_custom.launch.py` | `slam_toolbox/launch/online_async_launch.py` | SLAM 설정 파일 기본 경로를 **내 `config/mapper_params_online_async.yaml`**로 (Lifecycle 노드로 configure → activate 자동 진행) |
| `config/mapper_params_online_async.yaml` | `slam_toolbox/config/` | 보정 주기 강화 값 (0.1 / 0.05 / 0.05) |
| `config/turtlebot3_burger_bridge.yaml` | `turtlebot3_gazebo/params/` | Gazebo ↔ ROS2 토픽 연결표 (원본 상태) |
| `config/ekf.yaml` | `7_sensor_fusion/config/` | 보관용 (현재 launch에서 사용하지 않음) |
| `models/turtlebot3_burger/*` | `turtlebot3_gazebo/models/turtlebot3_burger/` | 로봇 모델 (원본 상태, LiDAR `stddev` 0.01). 노이즈·센서 실험은 이 파일에서 한다 |
| `setup.py` | | `glob`으로 launch(`*.launch.py`), config(`*.yaml`), models(`*`) 설치 |

### 14.5 `9_navigation`

| 파일 | 원본 | 역할 |
|---|---|---|
| `launch/my_nav_world.launch.py` | `8_custom_config/launch/my_world_edit.launch.py` | 커스텀 월드 + `launch_file_dir2`로 9번의 spawn 호출 |
| `launch/spawn_my_burger_edit.launch.py` | `8_custom_config/launch/spawn_my_burger.launch.py` | 모델과 bridge 모두 **9번 패키지**의 것을 사용 |
| `config/turtlebot3_burger_bridge.yaml` | `turtlebot3_gazebo/params/` | **`cmd_vel`의 `ros_type_name`을 `TwistStamped` → `Twist`로 수정** (16.3절) |
| `models/turtlebot3_burger/*` | `8_custom_config/models/` | 로봇 모델 |

### 14.6 `10_costmap`

| 파일 | 원본 | 역할 |
|---|---|---|
| `launch/nav_bringup_costmap.launch.py` | `nav2_bringup/launch/bringup_launch.py` | `bringup_dir2 = get_package_share_directory('10_costmap')`를 추가하고, `params_file` 기본값을 `bringup_dir2/config/nav2_params.yaml`로 수정. 내부의 localization·navigation launch는 원본 `nav2_bringup`의 것을 그대로 사용 |
| `config/nav2_params.yaml` | `nav2_bringup/params/nav2_params.yaml` | amcl, bt_navigator, controller_server(MPPI), local/global costmap, planner_server, behavior_server 등 Nav2 전체 설정. 최종 프로젝트까지 튜닝할 파일 |

현재 주요 설정값:

| 섹션 | 파라미터 | 값 |
|---|---|---|
| local_costmap | `width` × `height`, `resolution`, `rolling_window` | 3 × 3 m, 0.05, true |
| local_costmap | `robot_radius` / `inflation_radius` / `cost_scaling_factor` | 0.22 / 0.70 / 3.0 |
| global_costmap | `robot_radius` / `inflation_radius` / `cost_scaling_factor` | **0.5** (수업 중 실험값) / 0.7 / 3.0 |
| planner_server | `use_astar` / `tolerance` / `allow_unknown` | false (Dijkstra) / 0.5 / true |
| controller_server | MPPI `batch_size` / `time_steps` / `model_dt` | 2000 / 56 / 0.05 |

---

# Part 5. `/opt` 수정 기록과 파일 관계

## 15. `/opt`에서 수정하거나 가져온 파일
모든 경로는 `/opt/ros/jazzy/share/` 아래이다.

### 15.1 직접 수정했다가 복구한 파일

| 원본 경로 | 수정 내용 | 목적 | 최종 상태 |
|---|---|---|---|
| `slam_toolbox/config/mapper_params_online_async.yaml` | `resolution` 0.1, 0.01 실험 / 최소 시간·거리·각도 0.5 → 0.1, 0.05, 0.05 | 해상도 비교, 보정 주기 강화 | 수정본을 `8_custom_config/config/`로 복사 후 원본 복구 |
| `turtlebot3_gazebo/models/turtlebot3_burger/model.sdf` | LiDAR `stddev` 0.01 → 0.3 / IMU 플러그인 3줄 추가 / DiffDrive `publish_odom_tf false` | 센서 노이즈 실험, 센서 퓨전 | 백업으로 복구 후 원본 상태로 `8_custom_config/models/`에 복사 |
| `turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml` | `tf` 항목 주석 처리 | EKF와 TF 중복 발행 방지 | 백업으로 복구 후 원본 상태로 `8_custom_config/config/`에 복사 |

- 백업: `sudo cp 원본 원본.backup`, 복구: `sudo mv 원본.backup 원본`

### 15.2 복사해 와서 이름을 바꾼 파일

| 원본 (패키지/폴더/파일) | 새 위치와 이름 | 용도 |
|---|---|---|
| `turtlebot3_gazebo/launch/turtlebot3_world.launch.py` | `6_gazebo/launch/my_world.launch.py` | 커스텀 월드 실행 |
| ↳ (6번 파일) | `8_custom_config/launch/my_world_edit.launch.py` | 커스텀 월드 + 내 spawn |
| ↳ (8번 파일) | `9_navigation/launch/my_nav_world.launch.py` | Nav2용 월드 |
| `turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py` | `8_custom_config/launch/spawn_my_burger.launch.py` | 내 모델·bridge로 로봇 생성 |
| ↳ (8번 파일) | `9_navigation/launch/spawn_my_burger_edit.launch.py` | 9번 모델·bridge로 로봇 생성 |
| `slam_toolbox/launch/online_async_launch.py` | `8_custom_config/launch/online_async_custom.launch.py` | 내 SLAM 설정으로 SLAM |
| `slam_toolbox/config/mapper_params_online_async.yaml` | `8_custom_config/config/` (같은 이름) | SLAM 설정 |
| `turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml` | `8_custom_config/config/`, `9_navigation/config/` (같은 이름) | 토픽 연결 (9번은 `Twist`로 수정) |
| `turtlebot3_gazebo/models/turtlebot3_burger/` (폴더 통째로) | `8_custom_config/models/`, `9_navigation/models/` | 로봇 모델 |
| `robot_localization/params/ekf.yaml` | `7_sensor_fusion/config/ekf.yaml` (내용 새로 작성) | EKF 설정 |
| `nav2_bringup/launch/bringup_launch.py` | `10_costmap/launch/nav_bringup_costmap.launch.py` | 내 Nav2 설정으로 bringup |
| `nav2_bringup/params/nav2_params.yaml` | `10_costmap/config/nav2_params.yaml` | Nav2 전체 설정 |
| `5_slam/launch/my_slam.launch.py` (내 패키지) | `8_custom_config/launch/custom_slam.launch.py` | 전체 실행 묶음 |

## 16. 파일 호출 관계

### 16.1 `8_custom_config`

```
custom_slam.launch.py                                   ← 실행은 이것 하나
 ├─ SetEnvironmentVariable: TURTLEBOT3_MODEL=burger
 ├─ 8_custom_config/my_world_edit.launch.py             (월드)
 │    ├─ ros_gz_sim/gz_sim.launch.py                    서버(-r -s) + GUI(-g)
 │    │    └─ 6_gazebo/worlds/custom_world.world
 │    ├─ turtlebot3_gazebo/robot_state_publisher.launch.py   (launch_file_dir, 원본 사용)
 │    ├─ 8_custom_config/spawn_my_burger.launch.py      (launch_file_dir2)
 │    │    ├─ ros_gz_sim create  ← 8_custom_config/models/turtlebot3_burger/model.sdf
 │    │    └─ ros_gz_bridge      ← 8_custom_config/config/turtlebot3_burger_bridge.yaml
 │    └─ GZ_SIM_RESOURCE_PATH += turtlebot3_gazebo/models   (경기장·로봇 메시 검색 경로)
 ├─ 8_custom_config/online_async_custom.launch.py       (SLAM, Lifecycle 노드)
 │    └─ 8_custom_config/config/mapper_params_online_async.yaml
 ├─ rviz2 -d ~/.rviz2/firstattempt.rviz
 └─ gnome-terminal: ros2 run 3_lidar simple_recovery_oa  (3주차 패키지)
```

- 이렇게 묶은 이유: 로봇 모델, SLAM 설정, bridge 설정을 모두 내 패키지 안에서 관리하면 `/opt`를 수정하지 않고도 실험할 수 있고, 레포를 받은 사람도 같은 설정으로 실행할 수 있다.
- 확인: 실행 중 `ros2 param get /slam_toolbox minimum_travel_distance`가 원본(0.5)이 아니라 **0.05**로 나온다.

### 16.2 `9_navigation` + `10_costmap` (Nav2)

```
[터미널 1] 9_navigation/my_nav_world.launch.py
            ├─ 6_gazebo/worlds/custom_world.world
            └─ 9_navigation/spawn_my_burger_edit.launch.py
                 ├─ 9_navigation/models/turtlebot3_burger/model.sdf
                 └─ 9_navigation/config/turtlebot3_burger_bridge.yaml   (cmd_vel: Twist)
[터미널 2] rviz2 -d ~/.rviz2/globalcostmapaddpath.rviz
[터미널 3] 10_costmap/nav_bringup_costmap.launch.py  map:=…/custom_world.yaml
            ├─ params_file = 10_costmap/config/nav2_params.yaml
            ├─ nav2_bringup/localization_launch.py   (map_server, amcl)
            └─ nav2_bringup/navigation_launch.py     (planner, controller, behavior, bt_navigator …)
```

---

# Part 6. 개발 환경과 실행 방법

## 17. 개발 환경 및 의존성

| 항목 | 내용 |
|---|---|
| OS | Ubuntu 24.04 |
| 미들웨어 | ROS2 Jazzy (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`) |
| 시뮬레이터 | Gazebo (gz sim), TurtleBot3 burger |
| 빌드 도구 | colcon |
| 언어 | Python 3 |
| apt 패키지 | `ros-jazzy-turtlebot3-gazebo`, `ros-jazzy-turtlebot3-description`, `ros-jazzy-turtlebot3-teleop`, `ros-jazzy-ros-gz`, `ros-jazzy-ros-gz-sim`, `ros-jazzy-ros-gz-bridge`, `ros-jazzy-rviz2`, `ros-jazzy-slam-toolbox`, `ros-jazzy-nav2-map-server`, `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`, `ros-jazzy-robot-localization`, `ros-jazzy-rmw-cyclonedds-cpp` |
| 다른 주차 패키지 | `3_lidar` (3주차, `simple_recovery_oa`) — 5·7·8번 launch가 실행 |
| 패키지 간 의존 | `8_custom_config`, `9_navigation`은 `6_gazebo`의 월드 파일을 사용 |
| 환경 고정값 | 워크스페이스 경로 `~/robot_navigation/colcon_ws` (launch 안의 `source` 경로), RViz 설정 `~/.rviz2/firstattempt.rviz` |
| 환경 변수 | `export TURTLEBOT3_MODEL=burger` |

```bash
sudo apt update
sudo apt install ros-jazzy-turtlebot3-gazebo ros-jazzy-turtlebot3-description ros-jazzy-turtlebot3-teleop \
  ros-jazzy-ros-gz ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-rviz2 ros-jazzy-slam-toolbox \
  ros-jazzy-nav2-map-server ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-robot-localization ros-jazzy-rmw-cyclonedds-cpp
```

## 18. 실행 방법

### 18.1 다운로드와 빌드
launch 파일이 `~/robot_navigation/colcon_ws` 경로를 사용하므로 같은 위치에 워크스페이스를 만든다.

```bash
git clone https://github.com/rhkrdnwls/Robotics-202235006.git
R=$PWD/Robotics-202235006
WS=~/robot_navigation/colcon_ws
mkdir -p $WS/src $WS/map ~/.rviz2

cp -r $R/261129_202235006/3_lidar $WS/src/
cp -r $R/261205_202235006/{5_slam,6_gazebo,7_sensor_fusion,8_custom_config} $WS/src/
cp -r $R/261206_202235006/{9_navigation,10_costmap} $WS/src/
cp $R/261205_202235006/map/* $WS/map/
cp $R/261206_202235006/*.rviz ~/.rviz2/

cd $WS
colcon build
source install/setup.bash
export TURTLEBOT3_MODEL=burger
```

- 새 터미널마다 `source ~/robot_navigation/colcon_ws/install/setup.bash`를 먼저 실행한다 (`~/.bashrc`에 등록 권장).
- Gazebo가 남아 꼬이면 `pkill -9 gz; pkill -9 gz_sim; pkill -9 ruby`

### 18.2 SLAM과 지도 저장 (1일차)
```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py        # 터미널 1
rviz2 -d ~/.rviz2/firstattempt.rviz                              # 터미널 2
ros2 launch slam_toolbox online_async_launch.py                  # 터미널 3
ros2 run turtlebot3_teleop teleop_keyboard                       # 터미널 4 
ros2 run 3_lidar simple_recovery_oa                              # 터미널 5
ros2 run nav2_map_server map_saver_cli -f $HOME/robot_navigation/colcon_ws/map/world_map
```

### 18.3 AMCL (저장한 지도로 위치 추정)
```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
rviz2 -d ~/.rviz2/firstattempt.rviz
ros2 launch nav2_bringup bringup_launch.py map:=$HOME/robot_navigation/colcon_ws/map/world_map.yaml use_sim_time:=True
```
- RViz Map의 Durability Policy를 **Transient Local**로, ParticleCloud(`/particle_cloud`, Best Effort)와 PoseWithCovariance(`/amcl_pose`) 추가
- **2D Pose Estimate(P)**로 초기 위치와 방향을 지정

### 18.4 `5_slam`
```bash
ros2 launch 5_slam my_slam.launch.py     
ros2 run 5_slam random_motion           
```

### 18.5 `6_gazebo`
```bash
ros2 launch 6_gazebo my_world.launch.py
```

### 18.6 `7_sensor_fusion` (선택, `/opt` 수정 필요)
model.sdf에 IMU 플러그인 추가와 `publish_odom_tf false`, bridge의 `tf` 주석 처리를 한 상태에서 실행한다(15.1절). 실습 후 반드시 백업으로 복구한다.
```bash
ros2 launch 7_sensor_fusion sensor_fusion_slam.launch.py
```

### 18.7 `8_custom_config`
```bash
ros2 launch 8_custom_config custom_slam.launch.py
ros2 param get /slam_toolbox minimum_travel_distance 
```

### 18.8 Nav2 (2일차)
```bash
ros2 launch 9_navigation my_nav_world.launch.py                                   # 터미널 1
rviz2 -d ~/.rviz2/globalcostmapaddpath.rviz                                        # 터미널 2
ros2 launch 10_costmap nav_bringup_costmap.launch.py \
  map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml use_sim_time:=True autostart:=True   # 터미널 3
```
- RViz에서 **2D Pose Estimate(P)**로 초기 위치 → **2D Goal Pose(G)**로 목표 지정
- Lifecycle 확인: `ros2 lifecycle get /bt_navigator` (planner_server, controller_server, behavior_server도 같은 방법)
- 코스트맵 확인: RViz Add → By topic → `/global_costmap/costmap`, `/local_costmap/costmap` (Color Scheme: costmap)
- 파라미터 실시간 변경(테스트용):
```bash
ros2 param set /global_costmap/global_costmap robot_radius 0.105
ros2 param set /global_costmap/global_costmap inflation_layer.inflation_radius 0.4
ros2 param get /controller_server FollowPath.PathAlignCritic.cost_weight
```

---

# Part 7. 진행 과정과 결과 분석

## 19. 진행 과정

### 19.1 1일차 (12/05)
1. SLAM, Localization, 파티클 필터, ESS, AMCL 복습
2. 점유 격자 지도, 베이즈 정리, 확률 저장 방식, pgm/yaml 학습
3. RViz 설정 저장, TurtleBot3 월드에서 SLAM 후 지도 저장
4. SLAM 해상도(0.1, 0.01) 비교 후 원상복구
5. 저장한 지도로 AMCL 실행, QoS 설정, 초기 위치 지정, 대칭 구조에서 실패 확인
6. `5_slam` 생성, `random_motion`으로 고속 주행 시 SLAM 실패 확인
7. LiDAR 노이즈 0.3 실험 후 복구
8. Frontend/Backend, Factor Graph, Loop Closure 학습
9. `6_gazebo` 커스텀 월드 생성
10. 센서 퓨전(EKF) 시도 → `7_sensor_fusion`
11. SLAM 보정 주기 강화
12. `/opt` 원상복구, `8_custom_config`로 설정 파일 이전, `glob` 사용

### 19.2 2일차 (12/06)
1. Nav2 서버 구성, Lifecycle 학습
2. Nav2 실행 시 로봇이 움직이지 않는 문제 디버깅 → `9_navigation` (bridge `Twist`)
3. 초기 위치를 틀리게 주어 AMCL 실패와 회복 행동 관찰
4. 코스트맵 값·레이어 학습, RViz로 레이어별 확인
5. `10_costmap` 생성, `robot_radius`·`inflation_radius` 실험
6. Dijkstra/A*, Frontier Exploration, Lookahead, DWA/TEB/MPPI, MPPI Critic 학습
7. FSM과 Behavior Tree 학습, Nav2 BT 구조 확인

## 20. 실습 결과

| 실습 | 결과 |
|---|---|
| SLAM 지도 작성·저장 | 성공 (`world_map`) |
| 해상도 비교 | 0.10은 거칠고, 0.01은 촘촘하지만 연산량이 25배 → 0.05 사용 |
| AMCL | 초기 위치를 맞게 주면 성공. 대칭 월드에서 방향을 반대로 주면 반대편으로 확신(로컬 미니마) |
| 고속 주행 (`random_motion`) | 지도가 크게 망가짐 → SLAM 실패 원인 확인 |
| LiDAR 노이즈 0.3 | 레이저가 크게 흔들리고 Localization과 지도가 함께 망가짐 |
| 센서 퓨전 | 실행은 되었으나 지도 품질 개선 없음 (원인 20.1) |
| SLAM 보정 주기 강화 | 벽 충돌 시 지도가 여전히 망가지지만 보정 주기가 빨라진 것 확인 |
| `8_custom_config` | 커스텀 월드 + 내 모델 + 내 SLAM 설정으로 실행, `minimum_travel_distance` = 0.05 확인 |
| Nav2 자율주행 | bridge `Twist` 수정 후 2D Goal Pose로 목표 지점 도달 |
| 코스트맵 튜닝 | `robot_radius` 0.5에서 좁은 통로가 막힘, `inflation_radius` 0.1은 벽에 붙고 1.5는 지도 전체가 고비용 |

<!-- 스크린샷 추가: 정상 지도, random_motion 실패 지도, 8_custom_config 실행 화면, 코스트맵 레이어, Nav2 경로 -->

### 20.1 문제점과 원인

| 문제 | 원인 | 해결 / 보완 |
|---|---|---|
| 대칭 월드에서 AMCL이 반대편으로 수렴 | 같은 모양의 장소를 구분할 수 없음 (로컬 미니마), 특히 초기 방향을 반대로 준 경우 | 초기 위치·방향을 정확히 지정, 랜드마크가 있는 비대칭 환경(`custom_world`) 사용 |
| 고속 주행 시 지도 붕괴 | 스캔 사이 이동·회전량이 커서 Scan Matching 실패 | 적절한 속도로 주행, 보정 주기 강화 |
| 센서 퓨전 효과 없음 | 충돌 순간 이후 IMU 가속도가 0이 되어 "멈춤"과 "등속 이동"을 구분하지 못함. 충돌 감지 후 LiDAR와 비교하는 추가 로직이 필요 | 센서 퓨전 대신 LiDAR 보정 주기 강화로 대응 |
| `8_custom_config` 실행 시 기본 월드가 뜨고 일부 launch가 설치되지 않음 | 파일을 복사만 하고 launch 경로를 내 패키지로 바꾸지 않음, launch 이름이 `*.launch.py`가 아니어서 `glob`에 걸리지 않음, glob 패턴 오타(`config/*.launch.py`, `model/turtlebot3_buger`) | 파일 이름을 수업 규칙대로 변경, `custom_slam`·`my_world_edit` 경로 수정(`launch_file_dir2`), glob 수정 |
| `5_slam` 패키지를 찾지 못함 | 폴더 이름만 `5_slam`이고 `package.xml`, `setup.py`, `setup.cfg`, `resource`, 코드 폴더는 `5_nav` | 다섯 곳을 모두 `5_slam`으로 통일. ROS는 폴더 이름이 아니라 `package.xml`의 `<name>`으로 패키지를 인식한다 |
| Nav2 목표를 줘도 로봇이 움직이지 않음 | Nav2는 `/cmd_vel`을 `Twist`로 발행하는데 bridge는 `TwistStamped`로 구독 → 토픽 이름이 같아도 타입이 달라 연결되지 않음 | `9_navigation` bridge의 `ros_type_name`을 `Twist`로 수정 (`ros2 topic info /cmd_vel -v`로 확인). 대신 이 월드에서는 `TwistStamped`를 발행하는 주행 노드가 동작하지 않는다 |
| RViz에 지도가 안 보임 | map_server는 지도를 처음 한 번만 Transient Local로 발행 | RViz Map의 Durability를 Transient Local로 |
| 탈출 기제 주행으로 맵핑 시 지도가 겹쳐 그려짐 (노트북 재실습) | `simple_recovery_oa`가 구석에서 제자리 회전을 반복(로컬 미니마) → 바퀴 미끄러짐으로 오도메트리 회전 오차 누적 → Scan Matching이 틀린 방향에 맞춰짐 | teleop으로 천천히 주행하면 정상 지도. 주행 노드는 회전 제어 개선 필요(21절) |

## 21. 보완할 점
- **12/05(토): 수업 진행 속도를 따라가지 못해 실습을 당일에 끝내지 못했다.**
  - `5_slam`은 폴더 이름만 바꾸고 내부 패키지 이름(`package.xml`, `setup.py`, `setup.cfg`, `resource`, 코드 폴더)이 `5_nav`로 남았고, `setup.py`에 launch 설치 줄과 `random_motion` 실행 이름 등록이 빠졌다.
  - `8_custom_config`는 `/opt` 파일을 복사만 하고 launch 경로를 내 패키지로 연결하지 못해 실행하면 기본 월드가 떴고, `glob` 패턴 오타(`config/*.launch.py`, `model/turtlebot3_buger`)로 설정 파일과 로봇 모델이 설치되지 않았다.
- **12/06(일): Nav2 실습에서 RViz에 지도와 코스트맵이 제대로 뜨지 않았다.**
  - `nav2_bringup` 실행 인자를 잘못 써서(`:=` 앞뒤 공백, `map:=~/...`처럼 `~` 사용) `expected format '<name>:=<value>'` 에러로 bringup 자체가 실행되지 않았다. map_server와 AMCL이 켜지지 않아 `/map`이 오지 않았고 `map` 프레임도 생기지 않아 RobotModel에 `No transform` 에러가 났다.
  - RViz Map 디스플레이의 Durability가 기본값 Volatile이라, 지도를 처음에 한 번만 Transient Local로 보내는 map_server의 메시지를 놓쳤다.
  - Map 디스플레이를 여러 개 추가하면서 토픽을 구분하지 않아, 코스트맵용 디스플레이가 `/map`을 보고 있었다. 저장된 지도는 Trinary(0/100/−1)라서 팽창 영역(inflation)의 그라데이션이 나오지 않았다. ParticleCloud는 토픽이 지정되지 않은 상태였다.
  - 해결: `map:=$HOME/...` 형식으로 한 줄로 실행하고, Map 디스플레이의 Durability를 Transient Local로 바꾸고, 디스플레이 이름을 Map / Global Costmap / Local Costmap으로 바꿔 토픽을 `/map`, `/global_costmap/costmap`, `/local_costmap/costmap`으로 각각 지정한다.