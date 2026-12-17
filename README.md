# ROS 2 Yahboomcar 라인 추종 및 LiDAR 장애물 회피

카메라 기반 PID 라인 추종과 2D LiDAR 기반 5단계 유한상태기계(FSM) 장애물 회피를 ROS 2 노드로 구현한 자율주행 제어 프로젝트입니다. 4학년 1학기 AIoT 수업에서 실제 Yahboomcar(MicroROS-Pi5)로 구현한 제어 노드를 Gazebo Fortress 기반 SIL(Software-in-the-Loop) 환경으로 옮겨, 같은 코드로 주행을 재현하고 요구사항 기반 테스트 케이스로 정량 검증했습니다.

**주요 내용**

- 센서 인지 노드(`laser_obstacle_state`)와 주행 제어 노드(`follow_line_test`)를 `/obstacle_state` 토픽으로 분리해, 인지와 제어 로직을 독립적으로 수정하고 검증할 수 있도록 구성했습니다.
- 실차와 시뮬레이터에서 같은 노드를 실행할 수 있도록 입력 소스(카메라 장치 / ROS 이미지 토픽), QoS, LiDAR 각도 보정을 파라미터로 분리했습니다.
- 테스트 케이스 TC-01~05를 정의하고, 1차 SIL 검증에서 발견한 장애물 접촉 결함을 파라미터 재설계로 해결했습니다.

**Stack** ROS 2 Humble, Python, OpenCV, Gazebo Fortress, Ubuntu 22.04

---

## SIL 주행 데모

![SIL 통합 주행 데모](./docs/media/demo-avoidance.gif)

왼쪽은 Gazebo 3D 추적 시점, 오른쪽 위는 카메라 라인 검출 화면, 오른쪽 아래는 2D LiDAR 섹터 모니터입니다.

테스트 코스는 다음과 같이 구성했습니다. 초록색 테이프(폭 5cm) 직선 구간에 좌·우 원기둥 장애물 2개를 두고, 45° 좌회전 코너 2개를 지난 뒤, 다시 직선 구간에서 정면 중앙 장애물 1개를 회피합니다. 라인이 끝나는 지점에서는 Fail-Safe로 정지합니다.

## 시스템 구성

```mermaid
flowchart LR
    L["2D LiDAR / Gazebo Bridge"] -->|"/scan (LaserScan)"| N1["laser_obstacle_state.py<br/>각도·거리 섹터 분류"]
    N1 -->|"/obstacle_state (Int32)<br/>0:CLEAR 1:LEFT 2:RIGHT 3:CENTER"| N2["follow_line_test.py<br/>HSV 라인 검출 + PID + 5단계 FSM"]
    C["Camera / Gazebo Bridge"] -->|"VideoCapture(0) 또는<br/>/camera/image_raw (Image)"| N2
    N2 -->|"/cmd_vel (Twist)"| M["차동 구동 제어기"]
    N2 -->|"servo / beep"| H["Yahboomcar 하드웨어"]
```

### 장애물 인지 (`laser_obstacle_state.py`)

![2D LiDAR 섹터 모니터](./docs/media/sim-lidar-radar.gif)

- 유효 거리(0.15m ~ 0.37m) 안의 LiDAR 포인트를 정면(±3°), 좌측(+3° ~ +35°), 우측(−35° ~ −3°) 섹터로 분류합니다.
- 한 섹터에서 5개 이상의 포인트가 검출되면 장애물로 판단해, 단일 포인트 노이즈로 인한 오검출을 줄였습니다.

### 라인 추종 (`follow_line_test.py`)

![카메라 라인 검출 화면](./docs/media/sim-camera-hud.gif)

- 영상 하단 ROI에서 초록색 라인을 HSV로 추출하고, 라인 중심과 화면 중심의 차이를 PID로 조향합니다. 중심 ±40px 이내는 데드존으로 두어 직진 구간의 불필요한 조향을 줄였습니다.
- 파란색 장애물이 카메라 시야에 들어와도 라인으로 오인하지 않도록 파란색 영역(H 90~130)을 마스킹합니다.
- 라인이 검출되지 않으면 정지 명령(`Twist(0, 0)`)을 보내는 Fail-Safe를 적용했습니다.

### 회피 FSM

```mermaid
stateDiagram-v2
    [*] --> FOLLOW
    FOLLOW --> AVOID_TURN_OUT: 장애물 감지, 쿨다운 경과
    AVOID_TURN_OUT --> AVOID_PASS: turn_time 경과
    AVOID_PASS --> AVOID_RETURN: pass_time 경과
    AVOID_RETURN --> RECOVER_LINE: return_time 경과
    RECOVER_LINE --> FOLLOW: 라인 재검출 또는 timeout
```

장애물 위치에 따라 회피 방향을 정합니다. 좌측 장애물은 오른쪽으로, 우측 장애물은 왼쪽으로 피합니다. 정면 장애물은 별도 프로파일(회전 각속도, 통과 시간)로 회피합니다. 회피 후에는 쿨다운(4초)을 두어 같은 장애물에 대해 회피가 중복으로 실행되지 않도록 했습니다.

## SIL 검증

![SIL 검증 리포트](./docs/media/sil-verification-report.png)

`sim/sil_report.py`가 Gazebo의 실제 차량 위치(ground truth), `/obstacle_state`, `/cmd_vel`을 기록하고, 각 장애물과 차량 중심 사이의 최소 거리를 계산해 테스트 케이스를 판정합니다. 충돌 기준은 원기둥 반지름 0.060m와 차체 반폭 0.075m를 더한 0.135m입니다.

| 테스트 | 시나리오 | 통과 기준 | 결과 | 판정 |
| :---: | --- | --- | --- | :---: |
| TC-01 | 45° 좌회전 코너 2개 라인 추종 | 이탈 없이 90° 방향 전환 | 코스 이탈 없음 | PASS |
| TC-02 | 좌측 장애물 회피 후 복귀 | 최소 거리 > 0.135m, 라인 복귀 | 0.256m | PASS |
| TC-03 | 우측 장애물 회피 후 복귀 | 최소 거리 > 0.135m, 라인 복귀 | 0.227m | PASS |
| TC-04 | 정면 장애물 회피 후 복귀 | 최소 거리 > 0.135m, 라인 복귀 | 0.221m | PASS |
| TC-05 | 라인 종점 Fail-Safe 정지 | 라인 미검출 시 `Twist(0, 0)` | 즉시 정지 | PASS |

### 파라미터 튜닝 과정

1. **1차 검증에서 결함 발견:** 감지 거리 `ResponseDist=0.45m`, 측면 통과 시간 `SideAvoidPassTime=1.75s` 조건에서, 우측 장애물을 완전히 지나기 전에 라인으로 복귀하면서 최소 거리가 0.100m로 충돌 기준(0.135m)을 넘지 못했습니다.
2. **원인 분석 및 수정:** 감지 거리를 실차 기준에 가까운 0.37m로 조정하고, 회피 단계별 시간(`AVOID_PASS` 2.15s, `AVOID_RETURN` 0.85s)과 `RECOVER_LINE` 타임아웃(3.5s)을 다시 설계했습니다.
3. **2차 검증:** 좌·우·정면 장애물 모두 충돌 없이 통과했으며, 충돌 기준 대비 여유는 8.6cm ~ 12.1cm였습니다.

## 실행 방법

### Gazebo SIL 시뮬레이션 (Ubuntu 22.04, ROS 2 Humble)

```bash
# 터미널 1: Gazebo 시뮬레이터와 ROS 2 브리지 실행
./sim/launch_sim.sh

# 터미널 2: LiDAR 인지 노드, 라인 추종·회피 노드, LiDAR 섹터 모니터 실행
./sim/run_sil_nodes.sh
```

### 실제 Yahboomcar (MicroROS-Pi5)

```bash
python3 src/laser_obstacle_state.py
python3 src/follow_line_test.py
```

## 파일 구성

```text
ros2-yahboom-line-avoidance/
├── src/
│   ├── laser_obstacle_state.py     # LiDAR 섹터 분류 노드 (/scan → /obstacle_state)
│   └── follow_line_test.py         # PID 라인 추종 + 5단계 FSM 회피 제어 노드
├── sim/
│   ├── yahboomcar_description/     # Yahboom MicroROS-Pi5 URDF 및 3D 메시
│   ├── models/yahboomcar/          # Gazebo 차동 구동·LiDAR·카메라 모델 (SDF)
│   ├── worlds/room_line_avoidance.sdf  # SIL 테스트 코스
│   ├── bridge.yaml                 # ROS 2 ↔ Gazebo 토픽 브리지 설정
│   ├── lidar_sector_viewer.py      # LiDAR 섹터 모니터
│   ├── sil_report.py               # 주행 기록 및 TC-01~05 검증 리포트 생성
│   ├── render_clean_videos.py      # 이미지 토픽 기반 데모 영상·GIF 생성
│   ├── record_demo.sh              # 데모 녹화 스크립트
│   ├── launch_sim.sh               # Gazebo와 브리지 실행
│   └── run_sil_nodes.sh            # 제어 노드와 모니터 일괄 실행
└── docs/media/                     # 데모 GIF·MP4, 검증 리포트, 주행 기록 CSV
```
