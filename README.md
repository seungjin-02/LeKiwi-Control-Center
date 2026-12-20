# LeKiwi Control Center

**Raspberry Pi 모바일 로봇 제어 서버**

LeKiwi의 3륜 옴니휠 베이스와 SO-101 로봇팔을 스마트폰에서 제어한다. 서버가 세션 제어권, 조작 모드, 모터 피드백 및 캘리브레이션 상태를 관리하며, Wi-Fi AP와 시리얼 버스 간 제어 경계를 제공한다.

`Python` · `JavaScript` · `WebSocket` · `Linux` · `LeRobot 0.6.0` · `Feetech`

![LeKiwi system architecture](docs/diagrams/system-architecture.svg)

## Project Scope

Physical Labs의 기존 팔로워 캘리브레이션과 관절 조그 기반으로 모바일 제어 경로를 통합했다. 모터 드라이버는 LeRobot을 사용하며, 제어센터는 웹 입력 처리, 세션과 제어 상태, 장치 어댑터, 자동 복귀 및 Raspberry Pi 서비스 운영을 담당한다.

| 설계 문제 | 구현한 해결 방식 |
|---|---|
| 중복 제어권과 동시 시리얼 접근 | 단일 세션 소유권, 공통 `RLock`, 포트 독점 |
| 통신 지연 이후 남아 있는 모터 목표 | 타임스탬프 검사, 수동 입력 watchdog, 세션 만료 |
| 서버 목표와 실제 관절 위치의 차이 | 실측 위치 기반 조그, 속도 레지스터 readback, 추종 지연 감지 |
| EEPROM과 보정 파일의 부분 저장 실패 | 복구 스냅샷, 원자적 JSON 교체, 저장 후 대조 |

## Control Design

### 1. Exclusive ownership and command lifecycle

![Command lifecycle and expiration policy](docs/diagrams/control-flow.svg)

WebSocket은 서버의 최신 `stamp`를 기준으로 명령을 수락한다. 네트워크 송수신과 모터 제어 루프를 분리하고, 상태 변경과 시리얼 I/O는 공유 잠금 아래 직렬화한다. 따라서 다른 클라이언트가 제어 중인 모터 명령을 덮어쓰는 경로를 제한할 수 있다.

수동 입력이 250ms 동안 갱신되지 않으면 활성 목표를 제거한다. 베이스는 속도 0으로 정지시키고, 팔은 움직이던 관절의 실측 위치를 목표로 유지한다. 세션 유휴 시간이 1.5초를 넘으면 제어권을 해제한다.

**구현 경로** · [`server.session()`](src/lekiwi_control_center/server.py#L54) → [`Controller.tick()`](src/lekiwi_control_center/controller.py#L397) → [`Controller.run()`](src/lekiwi_control_center/controller.py#L510)

### 2. Feedback-based motion control

팔 제어 주기마다 `Present_Position`을 읽고 속도 설정에 비례하는 앞보기 거리를 계산한다. 선택한 관절과 보정 범위를 반영하여 `Goal_Position`을 전송한다. 초기 토크 활성화 시에는 현재 엔코더 위치를 목표에 복사해 이전 목표로 이동하는 위험을 줄인다.

| 제어 경로 | 명령 생성 방식 |
|---|---|
| 베이스 | 본체 속도 벡터를 3개 바퀴 속도로 투영. 최대 속도 제한 시 전체 비율 유지 |
| 엔드이펙터 | 각 관절 버튼·슬라이더의 입력을 실측 위치 기반의 다음 목표로 변환 |
| 로봇팔 조이스틱 | 조이스틱마다 우세 방향의 관절 하나 선택, 양쪽 최대 두 관절 직접 제어 |
| 자동 복귀 | 보정 중앙값 기준 팔 5관절을 70% 속도로 동시 복귀. 그리퍼 상태 유지, 추종 지연 시 단독 재시도 |

**구현 경로** · [`wheels.lerobot_body_to_wheel_raw()`](src/lekiwi_control_center/wheels.py#L24) · [`Controller.live_arm_step()`](src/lekiwi_control_center/controller.py#L465) · [`Pi.enable()`](src/lekiwi_control_center/device.py#L217)

### 3. Calibration persistence and recovery

![Calibration persistence and recovery](docs/diagrams/calibration-recovery.svg)

보정은 모터 EEPROM을 갱신하고 Raspberry Pi에 동일한 보정 데이터를 저장하는 과정이다. 작업 시작 시 이전 모터 보정값을 `.restore`에 기록하고, 새 JSON은 임시 파일 작성과 `fsync`, `os.replace`로 저장한다. 저장 파일과 EEPROM이 일치한 후에만 복구 표시를 제거한다. 중단 또는 불일치가 남은 상태에서는 팔 조작을 제한한다.

**구현 경로** · [`Pi.calibration()`](src/lekiwi_control_center/device.py#L301) · [`CalibrationSession`](src/lekiwi_control_center/calibration.py#L165) · [`save_calibration_file()`](src/lekiwi_control_center/calibration.py#L91)

## Engineering Trade-offs

| 설계 선택 | 장점 | 제약 |
|---|---|---|
| 단일 제어권 + 공유 잠금 | 상태 전이와 모터 접근 순서 일관성 | 긴 시리얼 I/O가 제어 루프와 사용자 명령을 지연시킬 수 있음 |
| 실측 위치 기반 조그 | 목표 누적 오차와 입력 해제 후 초과 이동 위험 감소 | 모터 피드백 지연·물리 하중에 따라 실제 추종 성능 변화 |
| EEPROM 복구 표시 + 파일 교체 | 중간 실패 이후 불일치 감지와 복구 경로 | 두 저장소에 대한 단일 원자적 트랜잭션은 제공되지 않음 |
| 대기 모드 진단 | 연속 제어와 진단 레지스터 조회의 경합 감소 | 동작 중 전체 모터 전압·온도의 연속 관측 제한 |

`33ms`, `250ms`, `1.5s` 등의 수치는 소프트웨어 제어 정책이다. 실제 정지 지연과 위치 추종은 버스 지연, 운영체제 스케줄링, 모터 하중에 영향을 받는다. 기체 자체 충돌과 장애물 회피는 이 제어센터의 구현 범위 밖이다.

## Repository Map

| 계층 | 주요 모듈 |
|---|---|
| Client / Transport | [`web/`](src/lekiwi_control_center/web) · [`server.py`](src/lekiwi_control_center/server.py) |
| Control | [`controller.py`](src/lekiwi_control_center/controller.py) · [`motion.py`](src/lekiwi_control_center/motion.py) · [`joint_jog.py`](src/lekiwi_control_center/joint_jog.py) · [`wheels.py`](src/lekiwi_control_center/wheels.py) |
| Device / Persistence | [`device.py`](src/lekiwi_control_center/device.py) · [`calibration.py`](src/lekiwi_control_center/calibration.py) |
| Runtime / Operations | [`cli.py`](src/lekiwi_control_center/cli.py) · [`health.py`](src/lekiwi_control_center/health.py) · [`preflight.py`](src/lekiwi_control_center/preflight.py) · [`install_pi.py`](src/lekiwi_control_center/install_pi.py) |

## Documentation

- [Architecture & Control Design](docs/ARCHITECTURE.md) — 통신 계약, 스레드 모델, 상태 전이, 제어 계산식 및 장애 처리
- [Deployment & Operation](docs/DEPLOYMENT.md) — Raspberry Pi 사전 점검, 실행 및 systemd 운영
- [Source Attribution](docs/PROVENANCE.md) — Physical Labs, LeRobot 재사용 및 프로젝트 통합 범위

장비 환경에서는 AP IPv4, 시리얼 포트와 로봇 ID를 지정해 제어센터를 실행한다. 모바일 접속 경로는 `http://<AP-IP>:8080/mobile/`이다.
