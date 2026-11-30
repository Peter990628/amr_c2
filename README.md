# ROS2 및 YOLOv8 기반 객체 인식 및 자율 추종 AMR

> 두산 ROKEY 부트캠프 AMR 미니 프로젝트 | 2026.06 | 팀 프로젝트

![ROS2](https://img.shields.io/badge/ROS2-22314E?logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white)
![YOLOv8](https://img.shields.io/badge/YOLOv8-111F68)
![Nav2](https://img.shields.io/badge/Navigation-Nav2-4285F4)
![TurtleBot4](https://img.shields.io/badge/Robot-TurtleBot4-009688)

## 주행 시연 (2배속)

<p align="center">
  <img src="assets/amr_demo_x2.gif" width="320" alt="붉은 RC카 및 TurtleBot4 테스트 주행 영상" />
</p>

<p align="center">
  붉은 RC카 이동 및 TurtleBot4 접근 주행 테스트 (2배속)<br>
  <a href="assets/amr_demo_x2.mp4">전체 테스트 주행 영상 (MP4)</a>
</p>

## 1. 프로젝트 개요

외부 웹캠에서 붉은 RC카를 인식하면 TurtleBot4가 출발하여 사전에 설정된 Waypoint를 순차적으로 주행하고, 이후 로봇에 장착된 OAK-D 카메라로 RC카의 위치를 추정하여 접근하는 AMR(Autonomous Mobile Robot) 시스템이다.

YOLOv8의 2D 객체 검출 결과와 Depth 정보를 결합해 카메라 좌표계의 3차원 위치를 계산하고, TF2를 이용해 Map 좌표계로 변환한다. 변환된 객체 위치를 Nav2 주행 목표로 연계하여 인식, 위치 추정, 판단 및 주행 제어를 하나의 ROS2 시스템으로 통합했다.

## 2. 개발 환경 및 기술 스택

| 구분 | 기술 |
|---|---|
| 로봇 플랫폼 | TurtleBot4 |
| 센서 | 외부 Webcam, OAK-D RGB-D Camera |
| 미들웨어 | ROS2, rclpy, ament_python |
| 개발 언어 | Python |
| 객체 인식 | Ultralytics YOLOv8, OpenCV, CvBridge |
| 위치 추정 | Camera Intrinsics, Depth, TF2 |
| 주행 및 시각화 | Nav2, AMCL, TurtleBot4Navigator, RViz2 |
| 협업 | Git, GitHub |

## 3. 시스템 아키텍처

```mermaid
flowchart TD
    W[외부 Webcam] --> R[red_car_detector]
    R -->|web_true| N[waypoint_nav_goal / FSM]
    C[OAK-D RGB Camera] --> Y[yolo_publisher_amr]
    C --> V[yolov8_obj_det_amr / 시각화 및 기록]
    Y -->|yolo_pos_amr| P[coordinate]
    D[Depth Image 및 CameraInfo] --> P
    P -->|center_true| T[cam_to_map / TF2]
    T -->|rc_pos| N
    A[AMCL] -->|amcl_pose| N
    N -->|Navigation Goal| NAV[Nav2]
    NAV --> B[TurtleBot4]
```

## 4. 주요 구현 기능

### 4.1. 붉은 RC카 학습 데이터 수집 및 YOLOv8 학습

실내 주행 환경에서 붉은 RC카를 인식하기 위해 직접 촬영한 이미지 151장을 수집하고, 해당 차량의 객체 검출을 위한 YOLOv8 모델을 학습했다. 학습된 모델 가중치 `v8_my_best_amrwc.pt`를 외부 웹캠 기반 출발 조건 판단과 AMR 탑재 카메라 기반 객체 검출에 활용했다.

- 수집 목적: 프로젝트 환경에 등장하는 붉은 RC카 검출
- 학습 결과물: [`v8_my_best_amrwc.pt`](v8_my_best_amrwc.pt)
- 활용: 외부 웹캠에서 출발 이벤트 판단, OAK-D RGB 영상에서 추종 대상의 중심 좌표 검출

학습용 원본 사진은 촬영 과정에서 포함된 제3자의 개인정보 보호를 위해 공개 배포 대상에서 제외한다. 학습 설정, 데이터 분할 비율, mAP 등은 저장소에서 확인되지 않아 별도 수치로 기재하지 않는다. 151장은 수집 이미지 수이며 최종 학습에 사용된 이미지 수를 의미하지 않는다.

### 4.2. 외부 웹캠 기반 출발 조건 판단

- YOLO 검출 결과에서 class ID 0을 RC카 검증 대상으로 사용한다.
- Confidence 0.8 이상인 검출이 50회 연속 유지될 때 출발 조건을 만족한다. 조건 미충족 시 누적 검출 횟수를 초기화한다.
- 검증 완료 후 3초 지연을 두고 `web_true` 토픽에 `True`를 50회 발행한다.

### 4.3. AMR 카메라 기반 객체 검출

- OAK-D RGB 압축 영상에서 YOLOv8 추론을 수행한다.
- `Car` 클래스 및 Confidence 0.7 이상인 검출 중 가장 신뢰도가 높은 Bounding Box를 선택한다.
- Bounding Box 중심 좌표 `(u, v)`를 `yolo_pos_amr` 토픽으로 전달하고 검출 결과를 시각화한다.

### 4.4. RGB-D 기반 3차원 위치 추정 및 TF2 변환

CameraInfo에서 초점 거리 `fx`, `fy`와 주점 `cx`, `cy`를 추출한다. 검출된 픽셀 위치의 Depth 값 `d`를 mm에서 m로 변환하고 핀홀 카메라 모델을 이용해 3차원 위치를 계산한다.

```math
X = \frac{(u-c_x)d}{f_x}, \qquad Y = \frac{(v-c_y)d}{f_y}, \qquad Z=d
```

계산된 위치를 `PointStamped`로 발행하고 TF2를 이용하여 `oakd_rgb_camera_optical_frame`에서 `map`으로 변환한다. 변환된 Map 좌표는 `rc_pos` 토픽으로 주행 노드에 전달된다.

### 4.5. 상태 머신 기반 자율주행 제어

TurtleBot4Navigator를 이용해 초기 위치를 설정하고 Nav2 활성화를 확인한다. 출발 신호 수신 후 도킹 상태라면 Undock을 수행하고, 지정된 2개 Waypoint를 순차적으로 주행한다. 이후 RC카의 Map 좌표를 목표로 갱신한다.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> GO_NEXT_WAYPOINT: 출발 신호
    GO_NEXT_WAYPOINT --> WAIT_WAYPOINT: 주행 목표 전송
    WAIT_WAYPOINT --> GO_NEXT_WAYPOINT: 도착 성공
    WAIT_WAYPOINT --> IDLE: 주행 실패
    GO_NEXT_WAYPOINT --> WAIT_RC_POS: 경로 완료
    WAIT_RC_POS --> WAIT_RC_GOAL: RC카 위치 수신 및 거리 1m 초과
    WAIT_RC_GOAL --> WAIT_RC_GOAL: 새로운 목표 위치 수신
    WAIT_RC_GOAL --> WAIT_RC_POS: 목표 완료 또는 1m 이내 접근
```

AMCL로 수신한 로봇의 위치와 RC카의 Map 좌표 사이의 유클리드 거리를 계산한다. 거리 1m 이내에서는 진행 중인 Navigation Task를 취소하고 다음 위치 정보를 기다린다. 이 거리는 소프트웨어의 목표 취소 기준이며 실제 정지 오차를 보장하는 값은 아니다.

## 5. ROS2 노드 및 주요 토픽

| 노드 | 주요 Subscribe | 주요 Publish |
|---|---|---|
| `red_car_detector` | 외부 Webcam (OpenCV) | `web_true`, `processed_image` |
| `yolo_publisher_amr` | `oakd/rgb/image_raw/compressed` | `yolo_pos_amr`, `processed_image/compressed` |
| `coordinate` | `yolo_pos_amr`, `oakd/stereo/image_raw`, `oakd/stereo/camera_info` | `center_true` |
| `cam_to_map` | `center_true`, TF2 | `rc_pos` |
| `waypoint_nav_goal` | `web_true`, `rc_pos`, `amcl_pose` | Nav2 Action을 통한 주행 목표 요청 |
| `yolov8_obj_det_amr` | `oakd/rgb/image_raw/compressed` | 검출 영상 및 로컬 기록 (ROS 토픽 발행 없음) |

프로젝트의 기본 로봇 Namespace는 `/robot2`이다. `cam_to_map`은 `/tf`, `/tf_static`을 `/robot2` 하위의 TF 토픽으로 리매핑한다.

## 6. 저장소 구성

```text
amr_c2/
├── mini_pjt/
│   ├── red_car_detector.py
│   ├── yolo_publisher_amr.py
│   ├── yolov8_obj_det_amr.py
│   ├── coordinate.py
│   ├── cam_to_map.py
│   └── waypoint_nav_goal.py
├── launch/
│   ├── total_test_ver1.launch.py
│   ├── total_test_ver2.launch.py
│   └── total_test_ver3_nolocrviznav.launch.py
├── assets/
│   ├── amr_demo_x2.gif        # 주행 시연 GIF
│   └── amr_demo_x2.mp4        # 전체 주행 영상 (2배속)
├── .gitignore                 # 학습용 원본 사진 추적 제외
├── v8_my_best_amrwc.pt         # YOLO 모델 가중치
├── points.txt                 # Waypoint 좌표 기록
├── package.xml
├── setup.py
└── LICENSE
```

## 7. 실행 방법

### 빌드

ROS2, TurtleBot4 Navigation, Nav2, OpenCV, NumPy, CvBridge 및 Ultralytics가 설치된 환경을 전제로 한다. 프로젝트 당시 ROS2 배포판과 라이브러리 버전은 저장소에서 명시적으로 확인되지 않는다.

```bash
mkdir -p ~/rokey_ws/src
cd ~/rokey_ws/src
git clone https://github.com/Peter990628/amr_c2.git mini_pjt
cd ~/rokey_ws
rosdep install --from-paths src/mini_pjt --ignore-src -r -y
colcon build --symlink-install --packages-select mini_pjt
source install/setup.bash
```

실행 전에 ROS2 underlay를 source하고, 각 YOLO 노드의 모델 파일 절대 경로를 실제 설치 위치에 맞게 수정한다. 외부 웹캠의 장치 번호, 로봇 Namespace, 초기 위치와 Waypoint, Map 파일 경로도 환경에 맞춰 설정해야 한다.

### 주행 시스템 실행

먼저 TurtleBot4 Localization, RViz2, Nav2를 실행한다. 저장소의 실행 메모 및 커밋 이력에서는 기반 시스템과 프로젝트 노드를 개별적으로 실행하는 방식이 사용되었다.

각 터미널에서 워크스페이스를 source한 뒤 다음 노드를 순서대로 실행한다.

```bash
ros2 run mini_pjt yolo_publisher_amr --ros-args -r __ns:=/robot2
ros2 run mini_pjt coordinate --ros-args -r __ns:=/robot2
ros2 run mini_pjt cam_to_map --ros-args -r /tf:=/robot2/tf -r /tf_static:=/robot2/tf_static
ros2 run mini_pjt waypoint_nav_goal --ros-args -r __ns:=/robot2
ros2 run mini_pjt red_car_detector --ros-args -r __ns:=/robot2
```

검출 시각화 전용 `yolov8_obj_det_amr`은 필요할 때 별도 터미널에서 실행할 수 있다. 각 YOLO 노드는 실행 시 현재 작업 디렉터리의 `output/`을 초기화하므로, 동시 실행 시 서로 다른 작업 디렉터리를 사용하고 기존 결과를 백업해야 한다.

기반 시스템을 이미 실행한 경우 `total_test_ver3_nolocrviznav.launch.py`로 프로젝트 노드 일부를 일괄 실행할 수도 있다. 출발 검출 노드는 별도로 실행해야 한다. 통합 Launch 실행 성공 여부는 별도 검증이 필요하다.

## 8. 구현 결과 및 개선 방향

### 구현 결과

- 외부 웹캠 기반 이벤트 발생과 AMR 출발 로직 구현
- Waypoint 주행과 객체 위치 기반 접근 제어를 상태 머신으로 통합
- RGB-D 기반 위치 추정과 TF2 좌표 변환을 Nav2 목표 생성에 연계
- 검출 결과 CSV, JSON 및 통계 저장 기능 구현

붉은 RC카 이동 및 TurtleBot4 접근 주행 테스트 영상은 상단 시연 자료에서 확인할 수 있다. 저장소에는 모델 가중치, 주행 좌표 및 통합 테스트 코드가 포함된다. 정량적 검출 성능(mAP), 위치 추정 오차 및 주행 성공률은 별도 측정 자료가 필요하다.

### 개선 방향

- RGB와 Depth 영상 정합 및 타임스탬프 기반 동기화
- TF2 변환 시점 일치, 오래된 객체 위치에 대한 Timeout 처리
- 목표 위치 갱신 주기 제한, 안전한 접근 목표 생성 및 정지 검증
- 모델 경로, Namespace, 정지 거리 등의 ROS2 Parameter화
- 초기 Launch 및 삭제된 노드의 entry point 정리
- 검출 로그 저장 경로 분리와 재현 가능한 실행 환경 구성

## 9. License

소스코드는 저장소의 [Apache License 2.0](LICENSE)을 따른다. 외부 라이브러리 및 모델 가중치의 사용 조건은 각각의 라이선스를 별도로 확인해야 한다.
