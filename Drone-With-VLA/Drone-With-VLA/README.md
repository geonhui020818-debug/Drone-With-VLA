# Drone With VLA (Vision-Language-Action)

> 자연어 명령으로 드론을 제어하는 AI 비행 시스템  
> PX4 + ROS2 + Gemini 2.5 Flash 기반 시뮬레이션

---

## 프로젝트 개요

기존 RC 조종기(QGC) 방식은 전문적인 훈련과 높은 숙련도를 요구합니다.  
이 프로젝트는 사용자의 **자연어 명령**을 LLM이 해석하여 드론 비행 좌표(JSON setpoints)로 변환하고, ROS2를 통해 PX4 FC에 전달하는 **직관적인 드론 제어 시스템**입니다.

```
사용자 자연어 → Gemini 2.5 Flash → JSON setpoints → ROS2 → uXRCE-DDS → PX4 FC → 드론 비행
```

---

## 시스템 아키텍처

```
┌──────────────────────────────┐
│  사용자 (자연어 명령 / 음성)   │
└──────────────┬───────────────┘
               │
               ▼
┌──────────────────────────────────────────────────────────┐
│  LLM: Gemini 2.5 Flash (Vertex AI)                       │
│  - NED 좌표계 기반 setpoint 생성                          │
│  - Few-Shot 프롬프트 / JSON 포맷 강제                     │
└──────────────────────────────┬───────────────────────────┘
                               │ JSON setpoints
                               ▼
┌──────────────────────────────────────────────────────────┐    ┌─────────────────────┐
│  Raspberry Pi 4 / Ubuntu - ROS2 Humble                   │    │  QGC 지상관제        │
│                                                          │    │  (상태 텔레메트리)   │
│  ┌─────────────────────┐   ┌──────────────────────────┐  │◄---│                     │
│  │  JSON Parser        │   │  MAVLink Router          │  │    └─────────────────────┘
│  │  → ROS2 토픽 변환    │   │  FC 상태 → QGC 포워드 ──►│  │
│  └──────────┬──────────┘   └─────────────┬────────────┘  │
└─────────────┼───────────────────────────┼────────────────┘
              │                           │ ▲ (상태 피드백)
              ▼                           ▼ │
┌──────────────────────────────────────────────────────────┐
│  uXRCE-DDS Bridge                                        │
└──────────────────────────────┬───────────────────────────┘
                               │ ▲
                               ▼ │ (센서 데이터 피드백)
┌──────────────────────────────────────────────────────────┐
│  PX4 FC (센서 / 모터 / 항법)                              │
└──────────────────────────────────────────────────────────┘

━ 실선: 명령 흐름   ◄--- 점선: 상태 피드백
```

---

## 개발 환경

| 항목 | 스택 |
|------|------|
| OS | Ubuntu 22.04 |
| 비행 제어 | PX4 Autopilot |
| 미들웨어 | ROS2 Humble |
| 통신 브릿지 | uXRCE-DDS (μXRCE-DDS) |
| 지상관제 | QGroundControl (QGC) |
| LLM | Gemini 2.5 Flash (Google Vertex AI) |
| 언어 | Python 3 |
| 시뮬레이터 | Gazebo Harmonic |

---

## 디렉토리 구조

```
Drone-With-VLA/
│
├── README.md
├── .gitignore
│
├── docs/
│   └── presentation.pdf          # 프로젝트 발표 자료
│
├── config/
│   └── vertexai_config.yaml      # GCP 프로젝트/리전 설정 (API key 제외)
│
└── ws_ros2/                       # ROS2 워크스페이스
    └── src/
        └── drone_pilot/           # 핵심 패키지
            ├── drone_unified.py       # 메인 노드 (LLM 호출 → ROS2 발행)
            ├── llm_client.py          # Vertex AI Gemini 클라이언트
            ├── prompt.py              # 시스템 프롬프트 (NED 좌표계, Few-Shot)
            └── position_tracker.py    # @track_position, @resolve_recall 데코레이터
```

---

## 지원 명령어

| 유형 | 예시 |
|------|------|
| 기본 제어 | `"5m 이륙해"`, `"착륙해"` |
| 상대 이동 | `"앞으로 3m 가"`, `"오른쪽으로 2m 가"`, `"여기서 2m 더 올라가"` |
| 시계 방향 | `"9시 방향으로 2m 전진해줘"`, `"3시 방향으로 1m 가"` |
| 위치 복귀 | `"이전 위치로 돌아가"`, `"처음 위치로 돌아가"` |
| 복합 명령 | `"3m 이륙 후 90도 회전하고 앞으로 3m 이동해줘"` |

---

## 프롬프트 설계 핵심

- **NED 좌표계 명시**: X(북) / Y(동) / Z(하, 고도 5m = z=-5) / yaw(라디안, 북=0, 시계방향+)
- **기수(Heading) 기준 이동**: 드론이 바라보는 방향(yaw) 기준으로 전후좌우 삼각함수 연산
- **시계 방향 하드코딩**: 1시~12시 회전각(rad) 사전 매핑 → LLM 연산 오류 제거
- **최단 거리 정규화**: 각도 범위(-π ~ π) 초과 시 보정 (예: 9시 방향 = -90°, +270° 아님)
- **Few-Shot 예시 5개**: JSON 외 출력 완전 차단
- **비홀로노믹 시퀀스**: 시계 방향 명령 → [1단계: 제자리 회전] → [2단계: 전진] 2단계 분리

```python
# 출력 포맷 예시
{"setpoints": [
  {"x": 3.0, "y": 0.0, "z": -5.0, "yaw": 0.0}
]}

# 위치 복귀
{"setpoints": [{"recall": "previous"}]}
{"setpoints": [{"recall": "first"}]}
```

---

## 설치 및 실행

### 1. 기반 환경 설치

이 프로젝트는 아래 템플릿을 기반으로 합니다:

```bash
git clone --recursive https://github.com/youngmo123/PX4-ROS2-Gazebo-Drone-Simulation-Template.git
cd PX4-ROS2-Gazebo-Drone-Simulation-Template
./install_px4_gz_ros2_for_ubuntu.sh
```

### 2. 이 레포 클론

```bash
git clone https://github.com/<your-username>/Drone-With-VLA.git
```

### 3. Vertex AI 설정

```bash
# config/vertexai_config.yaml 수정
project: "your-gcp-project-id"
location: "us-central1"
model: "gemini-2.5-flash"
```

```bash
# GCP 인증
gcloud auth application-default login
```

### 4. 시뮬레이션 실행 순서

**터미널 1 — QGroundControl**
```bash
./QGroundControl-x86_64.AppImage
```

**터미널 2 — uXRCE-DDS Agent**
```bash
MicroXRCEAgent udp4 -p 8888
```

**터미널 3 — PX4 SITL + Gazebo**
```bash
cd ~/PX4-Autopilot
PX4_SYS_AUTOSTART=4010 \
PX4_SIM_MODEL=gz_x500_mono_cam \
PX4_GZ_WORLD=baylands \
PX4_GZ_MODEL_POSE="1,1,0.1,0,0,0.9" \
build/px4_sitl_default/bin/px4
```

**터미널 4 — ROS2 드론 제어 노드 (LLM)**
```bash
cd ~/Drone-With-VLA/ws_ros2
colcon build
source install/local_setup.bash
ros2 run drone_pilot drone_unified
```

---

## 시뮬레이션 데모

[![시뮬레이션 영상](https://img.shields.io/badge/Demo-Google%20Drive-blue)](https://drive.google.com/file/d/1wd5xIbio-LtGJJmmiaymKZHPDSKUcjl/view?usp=drive_link)

시뮬레이션 검증 항목:
- ✅ 이륙 / 착륙
- ✅ 위치 복귀 (이전 위치 / 처음 위치)
- ✅ 상대 이동 (앞 3m, 왼쪽 1m)
- ✅ 시계 방향 제어 (3시 방면 이동)

---

## 알려진 문제 및 향후 계획

| 문제 | 상태 | 해결 방향 |
|------|------|-----------|
| PX4 메시지 버전 호환 | ✅ 해결 | px4_msgs / PX4 펌웨어 / uXRCE-DDS 버전 통일 |
| LLM 응답 지연 (2~3초) | 🔄 진행중 | 엣지 LLM 온디바이스 탑재 → 0.3초 이하 목표 |
| Wi-Fi 범위 이탈 시 통신 두절 | 🔄 진행중 | LTE/5G 모듈 탑재 |
| 착륙 후 자동 disarm 없음 | 🔄 진행중 | 착륙 완료 감지 후 disarm 명령 자동 발행 |
| position_history 무한 증가 | ✅ 해결 | `deque(maxlen=50)` 으로 교체 |

### 향후 로드맵

```
Phase 1: 자연어 비행          ✅ 완료
Phase 2: 음성 인식 통합        🔄 진행중
Phase 3: 비전 장애물 회피      📋 예정 (Depth Camera + NAV_PATHPLANNING)
Phase 4: 자율 정찰 비행        📋 예정 (DO_REPOSITION + DO_SET_ROI)
```

---

## 크레딧

- 기반 시뮬레이션 템플릿: [PX4-ROS2-Gazebo-Drone-Simulation-Template](https://github.com/youngmo123/PX4-ROS2-Gazebo-Drone-Simulation-Template)
- LLM: [Google Vertex AI — Gemini 2.5 Flash](https://cloud.google.com/vertex-ai)
- 비행 제어: [PX4 Autopilot](https://px4.io/)
- 미들웨어: [ROS2 Humble](https://docs.ros.org/en/humble/)

---

## 라이선스

MIT License
