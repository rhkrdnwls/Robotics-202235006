# 자율주행 부트캠프 3주차: LiDAR, TF, SLAM

## 프로젝트 개요
- 실습 기간: 2026.11.28(토) ~ 2026.11.29(일)
- 작성자: 202235006 곽우진

---

## 1. 자율주행 시스템 구조

### 1.1 고수준 처리
- MCU는 연산 능력이 부족해서 컴퓨터 비전, 포인트 클라우드 처리, 경로 재계획처럼 계산이 많은 작업을 할 수 없다.
- 이런 작업은 1주차에서 다룬 High-Level 영역(PC, ROS2)에서 처리한다.

### 1.2 자율주행 파이프라인

| 단계 | 하는 일 |
|---|---|
| 인지 (Perception) | 센서로 주변 환경과 로봇의 위치를 파악한다 |
| 계획 (Planning) | 목적지까지 어떻게 이동할지 정한다 |
| 제어 (Control) | 계획에 맞게 모터를 움직인다 |

- 로봇은 스스로 자신의 위치를 알지 못하므로, 위치 추정(Localization)도 인지 단계에 포함된다.

### 1.3 Physical AI와 AMR
- Physical AI는 실제 세계에서 움직이는 AI로, 휴머노이드, 자율주행 차량, 드론, AGV/AMR이 있다.
- AGV는 정해진 경로(바닥 라인 등)를 따라 이동하고, AMR(Autonomous Mobile Robot)은 스스로 판단해 경로를 정한다.
- 수업의 목표는 AMR이다.

---

## 2. 센서

| 센서 | 측정하는 것 | 한계 |
|---|---|---|
| IMU | 가속도, 각속도 | 시간이 지날수록 오차가 누적된다 (드리프트) |
| GNSS | 위성 신호로 위치 계산 (삼각 측량) | 실내에서는 신호가 잡히지 않는다 |
| 인코더 | 바퀴의 회전량 | 바퀴가 미끄러지면 실제 이동과 달라진다 |
| LiDAR | 주변 물체까지의 거리 | 투명하거나 반사가 심한 물체에 약하다 |

- LiDAR는 레이저를 쏘고 돌아오는 시간을 측정해 거리를 구한다.

```
거리 = 빛의 속도 × 왕복 시간 / 2
```

- 2D LiDAR는 한 평면을 360° 측정하고, 3D LiDAR는 여러 층을 측정해 포인트 클라우드를 만든다.
- LiDAR 데이터를 시각화한 점은 지도가 아니라 원시 데이터이다.
- 센서는 성능, 연산량(실시간성), 가격 사이의 트레이드오프를 고려해 선택한다. 로보틱스는 최고가 아니라 최선을 찾는 것이다.

---

## 3. 시뮬레이션 환경

### 3.1 Gazebo와 TurtleBot3
- Gazebo는 물리 엔진이 있는 로봇 시뮬레이터이다.
- TurtleBot3는 바퀴 2개로 움직이는 차동 구동 로봇이며, 2D LiDAR가 달려 있다.
- 바퀴가 2개이므로 앞뒤 이동(`linear.x`)과 제자리 회전(`angular.z`)만 가능하다.

### 3.2 주요 토픽

| 토픽 | 메시지 타입 | 내용 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/TwistStamped` | 로봇에게 보내는 속도 명령 |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR 측정값 |
| `/odom` | `nav_msgs/Odometry` | 바퀴 회전으로 추정한 위치와 방향 |
| `/tf` | `tf2_msgs/TFMessage` | 프레임 사이의 좌표 변환 |

### 3.3 LaserScan 구조

| 필드 | 값 (TurtleBot3) | 의미 |
|---|---|---|
| `header.frame_id` | LiDAR 프레임 | 측정값의 기준 좌표계 |
| `angle_min` | 0 | 첫 번째 측정 각도 (rad) |
| `angle_max` | 약 2π | 마지막 측정 각도 (rad) |
| `angle_increment` | 약 1° (0.0175 rad) | 측정 사이의 각도 간격 |
| `range_min` / `range_max` | 0.12m / 3.5m | 측정 가능한 거리 범위 |
| `ranges` | 360개 | 각도별 거리값 배열 |

- `ranges[0]`이 정면이고, 반시계 방향으로 각도가 커진다. `ranges[90]`은 왼쪽, `ranges[270]`은 오른쪽이다.
- 측정 범위를 벗어나면 `inf`가 들어오므로, 계산 전에 걸러야 한다.

### 3.4 RViz2
- RViz2는 토픽 데이터를 화면에 보여주는 시각화 도구이다.
- Add 버튼으로 RobotModel, LaserScan, TF, Map, MarkerArray 등을 추가한다.
- LiDAR 토픽은 QoS를 Best Effort로 받는다. 센서 데이터는 일부를 놓쳐도 다음 값이 바로 들어오므로, 재전송보다 최신 데이터를 빠르게 받는 것이 중요하다.

### 3.5 디버깅 명령어

| 명령어 | 설명 |
|---|---|
| `ros2 topic list` | 현재 토픽 목록 |
| `ros2 topic echo 토픽이름` | 토픽 메시지 출력 |
| `ros2 topic info -v 토픽이름` | 메시지 타입, 발행/구독 노드, QoS 확인 |
| `ros2 run turtlebot3_teleop teleop_keyboard` | 키보드로 로봇 조종 |

---

## 4. 장애물 회피

### 4.1 단순 회피
- 정면 ±30°(`ranges[0:30]`, `ranges[-30:]`)의 최솟값이 기준 거리보다 가까우면 직진을 멈춘다.
- 왼쪽과 오른쪽의 평균 거리를 비교해 더 넓은 쪽으로 회전한다.
- 회전 각도를 따로 정하지 않아, 장애물이 시야에서 사라지는 순간 바로 직진한다.

### 4.2 상태 기계 (State Machine)
- 로봇의 동작을 상태로 나누고, 조건에 따라 상태를 바꾸는 구조이다.

| 상태 | 동작 | 전환 조건 |
|---|---|---|
| MOVE | 직진 | 정면에 장애물 → TURN |
| TURN | 목표 각도(30°)까지 회전 | 현재 yaw가 목표 yaw에 도달 → MOVE |

- 현재 방향(yaw)은 `/odom`의 쿼터니언을 오일러 각으로 바꿔서 구한다.
- 각도가 정확히 같아지는 순간은 거의 없으므로, 허용 오차(Tolerance, 0.05 rad) 안에 들어오면 도착한 것으로 본다.
- 각도 차이는 -π ~ π 범위로 정규화해서 계산한다. 정규화하지 않으면 179°와 -179°의 차이를 358°로 계산한다.

```python
diff = math.atan2(math.sin(target - yaw), math.cos(target - yaw))
```

### 4.3 로컬 미니마와 탈출 기제 (Recovery Action)
- 코너나 U자 구조에 들어가면 어느 쪽으로 30° 회전해도 다시 장애물이 보여, 제자리에서 회전만 반복한다. 이를 로컬 미니마(Local Minima)라고 한다.
- 갇힌 상태를 판단하고, 후진과 큰 회전으로 빠져나오는 동작을 추가했다.

| 상태 | 동작 | 전환 조건 |
|---|---|---|
| MOVE | 직진 | 정면 0.35m 안에 장애물 → TURN |
| TURN | 30° 회전 | 목표 yaw 도달 → MOVE, 갇힘 판단 → BACKUP |
| BACKUP | 후진 | 0.25m 후진, 4초 경과, 뒤쪽 장애물 중 하나 → ESCAPE_TURN |
| ESCAPE_TURN | 넓은 쪽으로 120° 회전 | 목표 yaw 도달 → MOVE |

- 갇힘 판단: 10초 안에 회전이 3번 이상 일어났는데, 처음 회전한 위치에서 0.3m도 벗어나지 못했으면 갇힌 것으로 본다.
- 후진할 때는 뒤쪽(`ranges[150:210]`)도 확인해 뒤에 있는 물체와 부딪히지 않게 한다.
- 탈출한 뒤에는 회전 기록을 지워 다시 처음부터 판단한다.

---

## 5. 회전 표현

### 5.1 오일러 각
- Roll(x축), Pitch(y축), Yaw(z축) 세 각도로 회전을 표현한다.
- 회전 순서에 따라 결과가 달라지므로 축 사이에 계층 구조가 생긴다.
- 특정 각도(Pitch 90°)에서 두 축이 겹쳐 자유도 하나를 잃는 짐벌락(Gimbal Lock)이 발생한다.

### 5.2 쿼터니언
- 쿼터니언은 회전축(x, y, z)과 회전량(w)으로 회전을 표현하며, 짐벌락이 없다.

```
q = (x, y, z, w)
x² + y² + z² + w² = 1
w = cos(θ/2)
```

- (0, 0, 0, 1)은 회전이 없는 상태이다. w = cos(θ/2) = 1이므로 θ = 0이다.
- z축으로만 회전하는 2D 로봇은 x = y = 0, z = sin(θ/2), w = cos(θ/2)이다.
- 2D 로봇도 ROS2에서는 3D 회전 구조를 그대로 사용한다.
- 직접 계산하지 않고 `euler_from_quaternion` 같은 함수로 변환해서 사용한다.

---

## 6. TF (Transform)

### 6.1 개념
- TF는 프레임(좌표계) 사이의 위치와 회전 관계를 관리하는 좌표 변환 시스템이다.
- 절대 좌표는 없고, 모든 프레임은 부모-자식 관계로 연결된 트리 구조를 이룬다.
- 센서는 각자 자기 프레임 기준으로 측정하므로, TF가 있어야 측정값을 로봇이나 지도 기준으로 바꿀 수 있다.

```
map → odom → base_footprint → base_link → base_scan (LiDAR)
                                        → imu_link
                                        → wheel_left_link, wheel_right_link
```

| 프레임 | 의미 |
|---|---|
| map | 지도 기준 좌표계 (SLAM이나 Localization이 만든다) |
| odom | 로봇이 출발한 위치를 원점으로 하는 좌표계 |
| base_link | 로봇 몸체 중심 |
| base_scan | LiDAR 위치 |

### 6.2 Static TF와 Dynamic TF

| 구분 | 관계 | 방송 방식 | 예 |
|---|---|---|---|
| Static TF | 변하지 않음 | 처음에 한 번 | base_link → LiDAR |
| Dynamic TF | 계속 변함 | 주기적으로 계속 | odom → base_link |

### 6.3 Broadcaster, Listener, Buffer
- Broadcaster는 프레임 사이의 관계를 방송한다. `publish` 대신 `sendTransform`을 사용한다.
- Listener는 방송된 TF를 받는다.
- Buffer는 받은 TF를 저장해 두는 곳이다. 좌표 변환이 필요할 때 Buffer에 저장된 관계를 이용해 계산한다.

### 6.4 TransformStamped 구조

| 필드 | 내용 |
|---|---|
| `header.stamp` | 시간 |
| `header.frame_id` | 부모 프레임 |
| `child_frame_id` | 자식 프레임 |
| `transform.translation` | 위치 (x, y, z) |
| `transform.rotation` | 회전 (쿼터니언 x, y, z, w) |

### 6.5 좌표 변환 예
- `hello_base_link → hello_laser`를 (0.2, 0.3, 1.0), 회전 없음으로 방송했다.
- base 원점 (0, 0, 0)을 laser 기준으로 바꾸면 (-0.2, -0.3, -1.0)이 된다. laser에서 보면 base는 반대 방향에 있기 때문이다.

```python
p = PointStamped()
p.header.frame_id = 'hello_base_link'                 # 기준 프레임
p.point.x, p.point.y, p.point.z = 0.0, 0.0, 0.0
result = self.buffer.transform(p, 'hello_laser')      # laser 기준으로 변환
```

### 6.6 RViz Fixed Frame
- Fixed Frame은 RViz가 화면의 원점으로 삼는 프레임이다.
- base_link로 두면 로봇은 고정되고 주변이 움직이는 것처럼 보인다.
- odom이나 map으로 두면 주변은 고정되고 로봇이 움직인다. 보통 odom이나 map을 사용한다.

---

## 7. LaserScan 좌표 변환

### 7.1 거리와 좌표
- `ranges`의 값은 거리일 뿐 좌표가 아니다.
- 각 측정값의 각도를 구한 뒤 삼각함수로 x, y 좌표를 구한다.

```
θ = angle_min + i × angle_increment
x = r × cos(θ)
y = r × sin(θ)
```

- 좌표는 (x, y, z)와 기준 프레임이 함께 있어야 의미가 있다. LaserScan 좌표의 기준은 LiDAR 프레임(`msg.header.frame_id`)이다.

### 7.2 구현 흐름
1. `/scan`을 구독하고, 스캔이 들어올 때마다 콜백을 실행한다.
2. `inf`, `nan` 등 유효하지 않은 값을 제외한다.
3. 각도를 계산하고 x, y 좌표를 구해 `PointStamped`에 넣는다. 헤더는 스캔 메시지의 헤더를 그대로 사용한다.
4. `buffer.transform()`으로 base_link 또는 odom 기준으로 변환한다.
5. 인덱스와 함께 좌표를 로그로 출력한다.

- 점 개수와 각도 간격을 몰라도 `angle_min`, `angle_increment`를 사용하면 계산할 수 있다.

---

## 8. LiDAR 매퍼

- 스캔 점을 고정 프레임(odom)으로 변환해 계속 누적하고, `MarkerArray`로 발행해 RViz에 표시한다.
- 로봇 기준(base_link)으로 쌓으면 로봇이 움직일 때마다 점이 같이 움직이므로, 고정 프레임으로 변환해야 한다.
- 점이 무한히 쌓이지 않도록 최대 개수(2,000개)를 정했다.
- 노이즈와 오도메트리 오차가 그대로 쌓이므로 지도처럼 보여도 실제 지도 작성(SLAM)은 아니다.

---

## 9. SLAM

### 9.1 개념
- SLAM(Simultaneous Localization And Mapping)은 위치 추정과 지도 작성을 동시에 하는 기술이다.
- 입력은 LiDAR, 카메라, IMU, 인코더 등의 센서 데이터이고, 출력은 지도와 로봇의 포즈(위치 + 방향)이다.

| | 필요한 이유 |
|---|---|
| 위치 추정에는 지도가 필요 | odom은 출발점 기준 상대 좌표이므로, 지도가 있어야 실제 위치를 알 수 있다 |
| 지도 작성에는 위치가 필요 | 정확한 위치를 알아야 측정한 데이터를 올바른 자리에 그릴 수 있다. 위치가 틀리면 지도가 왜곡된다 |

### 9.2 Odometry와 Localization의 차이
- Odometry는 바퀴 회전량으로 이동량을 추정하는 것이다. 센서 노이즈, 바퀴 미끄러짐(휠 슬립), 바닥 상태 때문에 오차가 계속 누적된다.
- 각도가 조금만 틀려도 이동할수록 최종 위치 오차가 커진다.
- Localization은 지도와 센서 측정값을 비교해서 위치를 보정하는 것이다. 따라서 Odometry만으로는 Localization이라고 할 수 없다.

### 9.3 SLAM의 종류

| 구분 | 내용 |
|---|---|
| LiDAR SLAM | LiDAR와 인코더 사용. 수업에서 사용한 방식 |
| Visual SLAM | 카메라 사용. 2D 영상에서 3D 정보를 얻어야 해서 오차가 크다 |

- 지도 종류: 2D 격자 지도(수업에서 사용), 3D 포인트 클라우드, 메시, 토폴로지 맵(공간을 그래프로 연결)

### 9.4 Online/Offline, Sync/Async

| 구분 | 의미 |
|---|---|
| Online | 이동하면서 실시간으로 SLAM을 수행한다 |
| Offline | 데이터를 모은 뒤 나중에 처리한다. 지도 품질이 더 좋다 |
| Async (비동기) | 데이터가 들어오는 즉시 처리한다 |
| Sync (동기) | 정해진 시점에 맞춰 처리한다 |

- 수업에서는 slam_toolbox의 Online Async 방식을 사용했다.

### 9.5 SLAM 실행과 TF 트리
- SLAM을 실행하면 `/map` 토픽이 생기고, TF 트리 맨 위에 map 프레임이 추가된다.
- `ros2 run tf2_tools view_frames`로 TF 트리를 PDF로 저장해 확인했다.

---

## 10. Localization

### 10.1 개념과 전제
- Localization은 지도 위에서 로봇의 포즈(x, y, 방향)를 추정하는 문제이다. 로봇의 포즈를 로봇 상태(Robot State)라고도 한다.
- 수업에서는 두 가지를 전제로 한다.
  - 시작 위치를 알고 시작한다.
  - 누군가 로봇을 들어서 옮기는 상황(Kidnapped Robot Problem)은 다루지 않는다.

### 10.2 Wheel Odometry
- 인코더는 바퀴가 돌 때 펄스(틱)를 센다. PPR(Pulse Per Revolution)은 바퀴 한 바퀴당 틱 수이다.
- 차동 구동(Differential Drive)은 조향 장치 없이 두 바퀴의 속도 차이로 방향을 바꾼다. 두 바퀴를 반대로 돌리면 제자리 회전이 가능해서 AMR에서 많이 사용한다.

### 10.3 LiDAR Odometry: ICP
- 이전 스캔과 현재 스캔을 맞춰서 로봇이 얼마나 회전하고 이동했는지 구한다(Scan-to-Scan Matching).
- 대표 알고리즘은 ICP(Iterative Closest Point)이다.

1. 이전 스캔을 점 집합 P, 현재 스캔을 점 집합 Q로 만든다.
2. 각 점에서 가장 가까운 점을 대응점으로 정한다.
3. 각 집합의 무게중심을 빼서 원점으로 옮긴다 (P', Q').
4. H = P'ᵀQ'를 SVD로 분해한다 (H = UΣVᵀ).
5. 회전 R = VUᵀ, 이동 t = Q의 무게중심 - R × P의 무게중심
6. 오차가 충분히 작아지거나 최대 반복 횟수에 도달할 때까지 2~5를 반복한다.

- 복도처럼 구조가 단순하거나 대칭인 곳에서는 이동해도 스캔 모양이 같아서 이동량을 구하기 어렵다.

### 10.4 Scan-to-Map
- Odometry로 이동한 위치를 예측하고, 그 위치에서 보여야 할 스캔을 지도와 비교해서 위치를 보정한다.
- 짧은 주기로 계속 보정해서 오차가 커지기 전에 바로잡는다.
- 실제로는 인코더 오도메트리와 LiDAR 오도메트리를 합쳐 예측하고, 지도와 비교해 보정하는 두 단계로 동작한다.

---

## 11. 확률적 위치 추정

### 11.1 칼만 필터 (Kalman Filter)
- 이전 상태로 현재 상태를 예측(Prediction)하고, 측정값으로 보정(Update)한다.
- 센서 측정값도 노이즈가 있으므로 정답으로 보지 않고, 예측값과 측정값을 함께 사용한다.
- 노이즈에 강하지만 선형 시스템만 다룰 수 있고, 오차가 정규분포라고 가정하며, 위치를 하나만 추정한다.

### 11.2 Deterministic과 Stochastic

| 구분 | 의미 |
|---|---|
| Deterministic | 하나의 답을 확정한다 |
| Stochastic | 여러 가능성을 확률 분포로 유지한다. 대칭 구조처럼 후보가 여러 개인 상황에 유리하다 |

### 11.3 몬테카를로 방법 (Monte Carlo)
- 무작위 샘플을 많이 뽑아 확률을 근사하는 방법이다.
- 오차는 1/√N에 비례해 줄어들므로, 샘플 수 N이 많을수록 정확하다.

### 11.4 파티클 필터 (Particle Filter)
- 파티클은 로봇이 있을 수 있는 위치 후보이다.

| 단계 | 내용 |
|---|---|
| 1. 초기화 (Initialization) | 파티클을 뿌리고 가중치를 모두 1/N으로 둔다 |
| 2. 예측 (Prediction) | 로봇이 이동한 만큼 모든 파티클을 이동시키고, 노이즈를 더해 실제 오차를 반영한다 |
| 3. 업데이트 (Update) | 각 파티클 위치에서 예상되는 스캔과 실제 스캔을 비교해 가중치를 다시 계산하고 정규화한다 (합 = 1) |
| 4. 리샘플링 (Resampling) | 가중치에 비례하는 확률로 중복을 허용해 다시 뽑는다. 가중치가 큰 파티클은 많이 남고 작은 파티클은 줄어든다 |

- 최종 위치는 가중치가 가장 큰 파티클로 정한다 (MAP, argmax).

### 11.5 다양성 저하와 해결 방법
- 리샘플링을 반복하면 파티클이 한곳에 몰려, 비슷하게 생긴 틀린 위치를 정답으로 확신할 수 있다.

| 해결 방법 | 내용 |
|---|---|
| 파티클 수 늘리기 | 가장 단순하지만 연산량이 늘어난다 |
| Jittering | 복제한 파티클에 노이즈를 더해 흩뜨린다 |
| Systematic Resampling | 누적 확률 분포(CDF)를 일정 간격으로 나누어 고르게 뽑는다 |
| Adaptive Resampling | 유효 샘플 수(ESS)가 낮을 때만 리샘플링한다. 불확실하면 새 파티클을 추가로 뿌린다 |

### 11.6 AMCL (Adaptive Monte Carlo Localization)
- 몬테카를로 방법과 Adaptive Resampling을 사용하는 Localization 알고리즘이다.
- 파티클 수가 고정되지 않는다. 위치가 확실하면 줄이고(예: 2,000 → 500), 불확실하면 늘린다(예: 500 → 1,500).
- 벽처럼 특징이 많은 곳에서 회전하면 파티클이 빠르게 모이고, 특징이 없는 빈 공간에서는 다시 퍼진다.

---

## 12. 주요 명령어

| 명령어 | 설명 |
|---|---|
| `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py` | TurtleBot3 Gazebo 월드 실행 |
| `ros2 launch turtlebot3_gazebo turtlebot3_dqn_stage1.launch.py` | 장애물 회피 실습용 월드 실행 |
| `rviz2` | RViz2 실행 |
| `ros2 launch slam_toolbox online_async_launch.py` | SLAM 실행 |
| `ros2 run tf2_tools view_frames` | TF 트리를 PDF로 저장 |
| `export ROS_DOMAIN_ID=번호` | 같은 번호를 쓰는 컴퓨터끼리만 통신하도록 설정 (현재 터미널에만 적용) |

---

## 13. 파일 구조

<!-- 실제 레포의 폴더 이름과 파일 이름에 맞게 수정 -->

```
Robotics-202235006/
└── 261129_202235006/        
    ├── README.md
    ├── setup.py
    ├── simple_oa.py
    ├── simple_recovery_oa.py
    ├── simple_yaw_oa.py
    └── recovery_code_viewFrames.pdf
```

| 파일 | 설명 |
|---|---|
| `simple_obstacle_avoider.py` | 정면 장애물을 감지하면 넓은 쪽으로 회전하는 단순 회피 |
| `yaw_obstacle_avoider.py` | odom의 yaw를 이용해 30°씩 회전하는 상태 기계 회피 |
| `escape_obstacle_avoider.py` | 상태 기계 회피에 갇힘 판단, 후진, 탈출 회전을 추가한 코드 |
| `tf_static.py` | hello_base_link → hello_laser, hello_imu 정적 TF 방송 |
| `tf_dynamic.py` | odom → base를 원 궤도로 움직이는 동적 TF 방송 |
| `tf_listener.py` | LaserScan을 좌표로 바꾸고 다른 프레임 기준으로 변환해 출력 |
| `lidar_mapper.py` | 스캔 점을 odom 기준으로 누적해 MarkerArray로 발행 |
| `frames.pdf` | SLAM 실행 중 TF 트리 |

---

## 14. 개발 환경 및 의존성

| 항목 | 내용 |
|---|---|
| OS | Ubuntu (수업 실습 PC 환경) |
| 미들웨어 | ROS2 (수업 실습 PC 환경) |
| 시뮬레이터 | Gazebo, TurtleBot3 (burger) |
| 빌드 도구 | colcon |
| 언어 | Python 3 |
| ROS2 패키지 | rclpy, geometry_msgs, sensor_msgs, nav_msgs, visualization_msgs, tf2_ros, tf2_geometry_msgs |
| 추가 패키지 | turtlebot3_gazebo, turtlebot3_teleop, slam_toolbox, tf2_tools, rviz2 |

---

## 15. 실행 방법

### 15.1 레포 다운로드와 빌드

```bash
git clone https://github.com/rhkrdnwls/Robotics-202235006.git
cd Robotics-202235006/261129_202235006/
rm -rf build install log    
colcon build
source install/setup.bash
```

- 새 터미널을 열 때마다 `source install/setup.bash`를 먼저 실행한다.
- TurtleBot3 모델이 설정되어 있지 않으면 `export TURTLEBOT3_MODEL=burger`를 먼저 실행한다.

### 15.2 장애물 회피 (1일차)

```bash
ros2 launch turtlebot3_gazebo turtlebot3_dqn_stage2.launch.py   # 터미널 1
ros2 run 3_lidar simple_recovery_oa.py                       # 터미널 2
```

### 15.3 TF 실습 (2일차)

```bash
ros2 run 4_transform tf_static      # 터미널 1
ros2 run 4_transform tf_listener    # 터미널 2
ros2 run 4_transform tf_dynamic     # 터미널 3
rviz2                               # 터미널 4: Fixed Frame을 odom으로 설정, TF 추가
```

### 15.4 LiDAR 매퍼

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py   # 터미널 1
ros2 run 4_transform lidar_mapper                          # 터미널 2
ros2 run 3_lidar escape_obstacle_avoider                   # 터미널 3
rviz2                                                      # 터미널 4
```

- RViz에서 Fixed Frame을 odom으로 두고, RobotModel, LaserScan, MarkerArray(`lidar_points`)를 추가한다.

### 15.5 SLAM

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py   # 터미널 1
ros2 launch slam_toolbox online_async_launch.py            # 터미널 2
ros2 run 3_lidar escape_obstacle_avoider                   # 터미널 3
rviz2                                                      # 터미널 4: Map(/map), TF 추가
ros2 run tf2_tools view_frames                             # 터미널 5: frames.pdf 생성
```

---

## 16. 진행 과정

### 16.1 1일차
1. 자율주행 파이프라인과 센서 종류 학습
2. Gazebo에서 TurtleBot3 실행, teleop으로 조종
3. `/scan`, `/odom`, `/cmd_vel` 토픽 구조 확인, RViz2에서 LaserScan 시각화
4. 단순 장애물 회피 코드 작성
5. odom의 yaw를 이용한 상태 기계 회피 코드 작성
6. 쿼터니언과 TF 개념 학습
7. 코너에 갇히는 문제를 해결하기 위해 탈출 기제 추가

### 16.2 2일차
1. 정적 TF Broadcaster, Listener, 동적 TF Broadcaster 작성
2. RViz Fixed Frame에 따라 화면이 달라지는 것 확인
3. 강사님이 방송한 LaserScan을 RViz 없이 좌표로 변환해 주변 모양 확인
4. LiDAR 매퍼 작성, 탈출 기제 코드로 주행하며 점 누적
5. SLAM 개념 학습, slam_toolbox로 지도 작성, view_frames로 TF 트리 확인
6. Localization, ICP, 칼만 필터, 파티클 필터, AMCL 학습

---


### 17 실습 결과

| 실습 | 결과 |
|---|---|
| 단순 장애물 회피 | 성공 |
| 상태 기계 장애물 회피 | 성공 |
| 탈출 기제 | 성공 |
| TF Broadcaster / Listener | 성공, base 원점을 laser 기준으로 바꾸면 (-0.2, -0.3, -1.0) 확인 |
| LaserScan 좌표 변환 | 성공, 주변 모양이 정사각형임을 확인 |
| LiDAR 매퍼 | 성공 |
| SLAM, view_frames | 성공, TF 트리 맨 위에 map 프레임이 추가된 것 확인 |

### 17.1 문제점과 원인


| 문제 | 원인 | 해결 / 보완 |
|---|---|---|
| 코너에서 좌우로 회전만 반복함 | 어느 방향으로 30° 돌아도 장애물이 보이는 로컬 미니마 상태이다 | 회전 횟수와 이동 거리로 갇힘을 판단하고, 후진 후 120° 회전하는 탈출 기제를 추가했다 |
| 평균 거리 계산이 맞지 않음 | 측정 범위를 벗어난 값이 `inf`로 들어온다 | `inf`, `nan`, 0을 제외하거나 최대 거리로 바꾼 뒤 계산했다 |
| 강사님이 방송한 LaserScan이 수신되지 않음 | 네트워크 연결과 ROS_DOMAIN_ID 문제 | 와이파이로 연결하고, 강사님과 같은 ROS_DOMAIN_ID를 현재 터미널에 설정했다 |

### 17.3 보완할 점
- 탈출 기제의 기준값(회전 3번, 10초, 0.3m)은 시뮬레이션에서 정한 값이므로, 다른 환경에서는 다시 조정해야 한다.
- 장애물 회피의 회전 각도를 odom의 yaw로 판단하기 때문에, 바퀴가 미끄러지면 실제 회전 각도와 달라질 수 있다.
- 오차가 쌓일 수도 있다.