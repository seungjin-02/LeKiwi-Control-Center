# LeKiwi Control Center

**스마트폰에서 이동로봇과 로봇팔을 제어하는 Raspberry Pi 기반 로봇 제어 서버**

LeKiwi의 3륜 옴니휠 모바일 베이스와 SO-101(5축 관절 + 그리퍼)을 하나의 모바일 웹 인터페이스로 제어한다. 라즈베리파이가 Wi-Fi AP를 통해 사용자 입력을 수신하고, 실측 관절 위치와 보정값으로 모터 명령을 생성한다. Physical Labs의 팔로워 캘리브레이션과 관절 조그 방식을 기반으로 모바일 제어권 관리, 제어 루프, 모터 통합 및 운영 진단을 구현했다.

`Python 3.11+` · `JavaScript` · `WebSocket` · `LeRobot 0.6.0` · `Feetech` · `Linux / Raspberry Pi`

## 1. 프로젝트 목적

스마트폰은 입력과 상태 표시를 담당하고, 로봇의 실제 제어는 Raspberry Pi에서 수행한다. 이동체와 로봇팔은 서로 다른 모터 동작 모드 및 제어 조건을 사용하므로, 하나의 제어 서버가 조작 모드와 토크, 보정 상태, 장치 접근 권한을 일관되게 관리한다.

| 설계 문제 | 구현 |
|---|---|
| 여러 클라이언트의 조작 충돌 | 단일 WebSocket 제어권과 모터 버스 직렬화 |
| 네트워크 지연·단절 이후의 지속 이동 | 명령 유효기간, 입력 watchdog, 세션 timeout |
| 팔의 실제 위치와 목표 위치 간 오차 | 실측 위치 기반 관절 조그와 추종 지연 감지 |
| 보정 중 전원·통신 장애 | 모터 보정 스냅샷, 복구 표시 파일, 원자적 JSON 저장 |

## 2. System Architecture

```mermaid
flowchart TB
    subgraph Mobile[Smartphone · Web Browser]
        direction LR
        UI[Control UI<br/>Drive · Arm · Calibration · Diagnostics]
        Client[Input Mapping<br/>WebSocket Client]
        UI <--> Client
    end

    subgraph Pi[Raspberry Pi · Python Process]
        direction TB
        Transport[HTTP UI / WebSocket Session<br/>server.py]
        Controller[Control State Machine<br/>controller.py]
        Loop[Control Worker<br/>Watchdog · Feedback JOG]
        Base[Omniwheel Kinematics<br/>wheels.py]
        Arm[Joint JOG & Bounds<br/>joint_jog.py · motion.py]
        Device[Hardware Adapter<br/>device.py]
        Calibration[Calibration Session<br/>calibration.py]
        Health[Idle Diagnostics<br/>health.py]
        Files[(Robot Calibration<br/>JSON · Restore Snapshot)]
        Journal[(systemd Journal)]
        Transport <-->|Commands / State| Controller
        Controller <-->|Shared RLock| Loop
        Loop --> Base
        Loop --> Arm
        Base --> Device
        Arm --> Device
        Controller --> Device
        Device --> Calibration
        Calibration <--> Files
        Controller --> Health
        Health -->|Register reads| Device
        Health --> Journal
    end

    subgraph Robot[LeKiwi Hardware]
        direction LR
        Bus[Feetech Serial Bus]
        Motors1[IDs 1–6<br/>SO-101 Arm + Gripper]
        Motors2[IDs 7–9<br/>Omniwheels]
        Bus <--> Motors1
        Bus <--> Motors2
    end
    Client <-->|Wi-Fi AP · HTTP / WS :8080| Transport
    Device <-->|LeRobot Motor API| Bus
```

**제어권의 중심은 서버의 [`Controller`](src/lekiwi_control_center/controller.py)다.** 브라우저는 조이스틱·슬라이더 입력을 명령으로 변환하고, 서버는 명령의 시간과 현재 모드를 확인한다. 제어 스레드는 실측 위치를 읽어 모터 목표를 계산하며, [`Pi` 하드웨어 어댑터](src/lekiwi_control_center/device.py)를 통해 Feetech 레지스터를 읽고 쓴다. 세션과 제어 스레드의 버스 접근은 동일한 `RLock` 아래에서 수행한다.

## 3. 제어 흐름

```mermaid
sequenceDiagram
    participant UI as Smartphone
    participant WS as WebSocket Session
    participant C as Controller
    participant W as Control Worker
    participant M as Motor Bus
    WS-->>UI: State + server stamp
    UI->>WS: move(mode, axes, speed, stamp)
    WS->>C: 제어권 · stamp · 모드 · 입력 확인
    C->>C: 명령 및 목표 갱신
    loop 제어 주기
        W->>C: watchdog 및 활성 입력 확인
        W->>M: Present_Position (팔)
        M-->>W: 실측 관절 위치
        W->>W: 목표 계산 및 가동 범위 제한
        W->>M: Goal_Position (선택된 관절)
    end
    WS-->>UI: 관절 위치 · 모드 · 토크 · 상태
    UI->>WS: stop / 조이스틱 해제
    WS->>C: 입력 및 목표 제거
    C->>M: 이동 축 실측 위치 유지
```

주행에서는 본체 좌표계의 전후·좌우·회전 입력을 3개 바퀴의 `Goal_Velocity`로 변환한다. 팔은 약 33ms 주기의 피드백 조그 경로를 사용해 매 주기 현재 각도를 기준으로 다음 위치 목표를 만든다. 수동 입력이 250ms 동안 갱신되지 않으면 정지하며, 세션 유휴 시간이 1.5초를 넘으면 제어권을 반납한다.

## 4. 핵심 제어 기능

| 기능 | 구현 방식 |
|---|---|
| 수동 주행 | 옴니휠 기구학으로 본체 속도 벡터를 바퀴별 raw 속도로 변환. 속도 제한 시 세 바퀴의 비율 유지 |
| 팔로워 캘리브레이션 | 중앙 자세 확정 → 가동 범위 측정 → 모터 EEPROM 기록 → JSON 저장 및 일치 확인 |
| 엔드이펙터 | 관절별 직접 조그 및 각도 슬라이더. 속도 설정은 모터 레지스터와 조그 목표 이동량에 연동 |
| 로봇팔 제어 | 왼쪽 조이스틱은 어깨 회전·높이, 오른쪽은 팔꿈치·손목 굽힘. 조이스틱마다 한 관절 선택, 손목 회전 슬라이더·그리퍼 버튼 |
| 중앙 자세 복귀 | 보정 중앙 기준으로 팔 5관절을 70% 속도로 동시 복귀. 그리퍼 상태 유지, 추종 지연 감지 |
| 운영 관리 | 모터 응답, 토크 상태, 전압·온도, CPU 온도 및 최근 제어 이벤트 표시 |

## 5. 소스코드 구조

```text
src/lekiwi_control_center/
├── web/             # 모바일 UI, 입력 매핑, 캘리브레이션 화면
├── cli.py           # 프로세스 실행 및 초기화·종료
├── server.py        # HTTP / WebSocket과 세션·명령 유효성
├── controller.py    # 제어 상태, 모드, watchdog, 자동 복귀
├── device.py        # 모터 버스 어댑터 및 레지스터 I/O
├── wheels.py        # 3륜 옴니휠 속도 변환
├── joint_jog.py     # 실측 위치 기반 조그 및 정지
├── motion.py        # 관절 순서 및 제어 범위
├── calibration.py   # 보정 단계, 파일 저장 및 복구
├── health.py        # 장치 진단과 이벤트
├── preflight.py     # 네트워크·시리얼·실행 환경 점검
└── install_pi.py    # systemd 서비스 유닛 생성·설치
```

## 6. 실행 및 문서

Raspberry Pi에 LeRobot 0.6.0 및 장비 드라이버가 설치된 환경에서 `python -m pip install -e .`로 설치한다. 장비별 AP IPv4, 시리얼 포트 및 로봇 ID를 지정하여 서버를 실행하면 스마트폰 브라우저에서 `http://<AP-IP>:8080/mobile/`로 접속할 수 있다.

- [Architecture & Control Design](docs/ARCHITECTURE.md) — 통신 계약, 동시성, 제어 계산, 보정 및 복구 설계
- [Deployment & Operation](docs/DEPLOYMENT.md) — Raspberry Pi 실행 및 서비스 운영
- [Source Attribution](docs/PROVENANCE.md) — Physical Labs·LeRobot 재사용 범위 및 프로젝트 통합 구현
