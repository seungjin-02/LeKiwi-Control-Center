# Architecture & Control Design

## 1. Runtime and hardware boundaries

제어센터는 Raspberry Pi의 단일 Python 프로세스로 실행된다. 스마트폰은 전용 Wi-Fi AP에 접속하고, HTTP로 화면을 로드한 뒤 WebSocket으로 입력과 상태를 교환한다. 로봇에 연결된 USB 시리얼 포트는 `device.Pi`가 소유한다.

![System architecture](diagrams/system-architecture.svg)

| 경계 | 책임 |
|---|---|
| Browser (`web/app.js`, `calibration.js`) | 입력 벡터 생성과 서버 상태 표시. 서버가 보내는 타임스탬프를 다음 명령에 포함 |
| Transport (`server.py`) | 정적 자산 경로, WebSocket 프레임 파싱, 단일 세션 제어권과 명령 시각 검사 |
| Controller (`controller.py`) | 모드 전환, 조작 입력·목표, 상태와 토크, 제어 주기, 오류 정지 |
| Hardware Adapter (`device.py`) | 정규화된 관절 위치 및 바퀴 raw 속도와 실제 모터 레지스터의 변환·읽기·쓰기 |
| Calibration (`calibration.py`) | 보정 상태 머신, EEPROM 업데이트, 파일 영속화 및 이전 보정 복구 |
| Diagnostics (`health.py`) | 대기 중 레지스터 조회, 최근 이벤트 및 시스템 로그 |

### Hardware map

| 그룹 | Motor ID | 제어 모드 | 주요 레지스터 |
|---|---:|---|---|
| SO-101 팔 | 1–5 | Position | `Present_Position`, `Goal_Position`, `Goal_Velocity` |
| 그리퍼 | 6 | Position | `Present_Position`, `Goal_Position`, `Torque_Limit` |
| 옴니휠 베이스 (왼쪽, 뒤, 오른쪽) | 7–9 | Velocity | `Goal_Velocity`, `Torque_Enable` |

팔은 각도(°), 그리퍼는 0–100 정규화 비율, 베이스는 m/s와 °/s를 내부 제어 단위로 사용한다. 실제 팔 범위는 보정값과 프로젝트의 관절 제한을 결합해 결정한다.

## 2. Ownership and concurrency

### 제어권과 I/O 직렬화

관련 코드 · [`server.session()`](../src/lekiwi_control_center/server.py#L54), [`Controller.run()`](../src/lekiwi_control_center/controller.py#L510)

`server.session()`은 `Controller.owner`가 비어 있을 때만 WebSocket에 제어권을 부여한다. 두 번째 연결에는 `denied`를 반환한다. 이 제어권은 특정 클라이언트의 세션 수명에 대응한다.

`Controller.run()`은 별도의 스레드에서 제어 루프를 실행한다. 세션은 네트워크 송수신을 잠금 밖에서 수행하며, 명령 검증·상태 변경·상태 조회는 제어 루프와 동일한 `RLock` 아래 수행한다. 속도 설정, 보정 및 모터 명령 또한 이 경로로 직렬화된다.

```mermaid
sequenceDiagram
    participant S as Session thread
    participant L as Shared RLock
    participant C as Controller / Bus
    participant W as Control worker
    S->>L: acquire
    L-->>S: granted
    S->>C: validate + update active intent
    S->>L: release
    W->>L: acquire
    L-->>W: granted
    W->>C: check watchdog + read + write
    W->>L: release
    S->>L: acquire
    S->>C: next state/command
    S->>L: release
```

버스의 프로세스 간 중복 접근을 줄이기 위해 시작 전 `preflight`의 `fuser` 점유 검사와 열린 포트에 대한 Linux `TIOCEXCL`을 사용한다. `TIOCEXCL`은 이미 열려 있는 포트까지 소급해 차단하지 않으므로 기존 제어 프로세스 종료가 선행되어야 한다.

**Trade-off.** 하나의 잠금으로 버스 트랜잭션과 상태 변경 순서를 유지할 수 있다. 반면 느린 시리얼 I/O는 사용자 명령과 watchdog 처리도 지연시킬 수 있다. 제어 주기와 timeout은 Python 소프트웨어의 설정값이며 하드 실시간 정지 기한은 별도의 하드웨어 정지 수단이 필요하다.

## 3. Communication contract and expiration policy

![Command lifecycle and expiration policy](diagrams/control-flow.svg)

WebSocket `/control`은 서버가 먼저 상태를 전송하고 다음 클라이언트 명령을 받는 요청–응답 루프로 동작한다. `stamp`는 서버의 monotonic clock 값을 사용한다. 클라이언트는 직전 서버 상태의 값을 그대로 되돌려 보낸다.

```json
{
  "op": "move",
  "mode": "eef",
  "layout": "joint-pads-locked",
  "axes": [1, 0, 0, -1, 0, 0],
  "speed": 40,
  "targets": [null, null, null, null, null, null],
  "stamp": 123.45
}
```

이 예시는 어깨 회전과 손목 굽힘을 지정한다. 실제 `stamp`는 직전 응답에서 받은 값을 사용한다. `axes`는 -1~1 사이의 유한한 값 6개이며, `targets`는 해당 관절의 목표 각도 또는 그리퍼 비율이다. 미선택 목표는 `null`이다.

| `op` | 추가 값 | 동작 |
|---|---|---|
| `mode` | `mode`, 팔 속도, `eef`의 `layout` | 대기 / 주행 / 관절 / 조이스틱 모드 선택 |
| `move` | `mode`, `axes`, `speed`, `targets` | 활성 입력 및 선택 관절 목표 갱신 |
| `return_pose` | `mode`, `speed` | 보정 중앙 자세로 자동 복귀 |
| `speed` | `speed` | 실제 팔 모터 속도 변경 |
| `stop`, `relax` | — | 이동 정지 / 명시적 팔 토크 해제 |
| `start`, `middle`, `ranges_start`, `finish`, `cancel` | — | 보정 단계 전이 |
| `heartbeat`, `inspect` | — | 세션 유지 / 대기 중 진단 |

상태 응답은 `mode`, `stage`, `ready`, `torque`, `fault`, `q`, `bounds`, `initialReady`, `returning`, `atInitial`, `health`, `stamp`를 포함한다. 브라우저는 이 값을 기준으로 조작 가능 여부 및 상태를 표시한다.

| 시간 조건 | 검사 위치 | 대응 |
|---|---|---|
| 상태 timestamp가 다르거나 400ms 초과 | `server.session()` | 입력 폐기, 정지 |
| 수동 `move` 갱신이 250ms 초과 | `Controller.tick()` | 활성 입력 제거 후 정지 |
| 유효한 세션 명령이 1.5초 초과 | `Controller.tick()` | 제어권 해제, 베이스 토크 해제, 팔 이동 정지 |
| WebSocket 응답 수신이 2초 초과 | `server.session()` | 연결 종료 처리 |
| 자동 복귀가 60초 초과 | `Controller.tick()` | 복귀 종료 및 오류 표시 |

`heartbeat`는 세션 유효기간만 갱신한다. 수동 조그의 watchdog은 `move`의 갱신 여부로 판단한다. 자동 복귀는 별도 완료 조건과 시간 제한을 가지며, 세션 단절·수동 조작·정지 명령으로 취소된다.

## 4. State model and motor ownership

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Drive: mode drive
    Idle --> Joint: mode joint + calibration ready
    Idle --> ArmPad: mode eef + calibration ready
    Drive --> Idle: mode idle or disconnect
    Joint --> Idle: mode idle or disconnect
    ArmPad --> Idle: mode idle or disconnect
    Idle --> Calibrating: start + arm torque off
    Calibrating --> Idle: finish or cancel
    Idle --> Fault: hardware error
    Drive --> Fault: hardware error
    Joint --> Fault: hardware error
    ArmPad --> Fault: hardware error
    Calibrating --> Fault: hardware error
```

제어 상태는 `mode`, 보정 단계 `stage`, 오류 `fault`, 토크 `arm_on`과 `base_on`으로 표현한다. 도식에서 `Fault`는 `fault=True`와 `mode=idle`의 조합이다. 정지 명령은 활성 입력을 지우며 모드 전환 여부는 명령 종류에 따른다. `mode=idle` 또는 연결 종료는 베이스 구동권을 해제한다.

팔은 중력 하중으로 인해 이동 정지 후 토크를 유지할 수 있다. 토크 해제는 별도의 `relax` 명령으로 처리한다. 주행 모드 전환은 베이스 모터를 활성화하며 팔 보정 여부와 독립적으로 동작한다. 주행 중 팔을 움직이는 명령은 거부한다.

### Arm torque activation

```mermaid
flowchart TB
    A[팔 조작 시작] --> B{보정 JSON 및 EEPROM 일치?}
    B -->|아니오| X[조작 거부]
    B -->|예| C[팔 Torque OFF 확인]
    C --> D[Position Mode 및 P/I/D 설정]
    D --> E[실측 위치와 범위 검사]
    E --> F[Goal_Velocity 적용 및 readback]
    F --> G[Torque_Limit 읽기]
    G --> H[Present Position을 Goal에 기록]
    H --> I[목표·현재 raw 위치 비교]
    I --> J[Torque ON 및 readback]
    J --> K[조작 활성]
```

팔의 초기 목표를 현재 위치에서 설정하여 이전 RAM 목표로 갑자기 이동하는 위험을 줄인다. 힘 한계는 모터의 `Torque_Limit`을 읽고 기존 값을 유지한다. 속도 레지스터 변경 실패 시 이전 확인값을 복구하며, 복구 실패 또는 토크 확인 실패는 오류 전이로 이어진다.

## 5. Motion control

### Omnidirectional base

관련 코드 · [`lerobot_body_to_wheel_raw()`](../src/lekiwi_control_center/wheels.py#L24)

주행 입력을 `u = (x, y, yaw)`로 정의한다. `x`는 전후, `y`는 좌우, `yaw`는 회전이며 각 입력에 속도 슬라이더 비율이 반영된다. `Controller.tick()`은 실기에서 다음 스케일을 사용한다.

```text
v_x = 0.12 × x [m/s]
v_y = 0.12 × y [m/s]
ω   = 25 × yaw [deg/s]
```

`wheels.lerobot_body_to_wheel_raw()`는 세 바퀴의 장착 각도를 이용해 본체 속도를 바퀴의 접선 방향으로 투영한다. `r=0.05m`, `R=0.125m`, `θᵢ=mountᵢ−90°`이며 장착각 배열은 `(240°, 0°, 120°)`이다.

```text
v_i = cos(θ_i) × v_x + sin(θ_i) × v_y + R × ω_rad
wheel_degps_i = (v_i / r) × (180/π)
raw_i = wheel_degps_i × (4096/360)
scale = min(1, 3000 / max(abs(raw_i)))   # raw가 모두 0이면 scale=1
Goal_Velocity_i = round(raw_i × scale)
```

바퀴 하나가 최대 raw 속도를 넘으면 전체 바퀴 속도를 같은 비율로 축소해 이동 방향과 회전 비율을 보존한다. 일반 주행은 `sync_write`로 바퀴 3개를 함께 명령하고, 정지 시에는 각 바퀴에 0을 기록한다.

### Feedback-based joint JOG

관련 코드 · [`live_arm_step()`](../src/lekiwi_control_center/controller.py#L465), [`set_arm_velocity()`](../src/lekiwi_control_center/device.py#L190)

엔드이펙터 버튼·슬라이더와 두 조이스틱의 팔 제어는 동일한 서버 조그 경로를 사용한다. 왼쪽 조이스틱은 어깨 회전·높이, 오른쪽은 팔꿈치·손목 굽힘이다. 브라우저가 우세한 입력 방향을 잠그며 중앙에 돌아오면 축을 재선택한다. 서버는 동일 조이스틱 양축 입력, 손목 회전과 조이스틱 동시 목표 등 허용되지 않는 조합을 거부한다.

```mermaid
flowchart LR
    U[Joint input] --> V[Speed 10–100%]
    V --> S[Goal_Velocity 100–1000]
    S --> Lead[Compute lead distance]
    Bus[Present_Position] --> Q[Measured q]
    U --> Goal[Select active joints<br/>Compute next target]
    Q --> Goal
    Lead --> Goal
    Goal --> Limit[Clip to target and calibrated bounds]
    Limit --> Write[Goal_Position sync_write]
    Write --> Bus
```

`Controller.live_arm_step()`은 약 33ms 주기로 현재 위치 `q`를 다시 읽는다. `direction`은 조그 입력의 부호이며, 슬라이더 목표가 있으면 그 목표까지의 오차만큼 이동량을 제한한다.

```text
raw_speed = 10 × speed_percent
lead = max(1, raw_speed × 360/4096 × 0.10)
q_goal = q_measured + sign(direction) × lead
q_goal = clamp(q_goal, min(q_measured, lower_bound), max(q_measured, upper_bound))
```

슬라이더의 경우 `q_goal = q_measured + clamp(target − q_measured, −lead, +lead)`로 계산한다. 현재 위치가 보정 제한을 2단위 넘게 벗어나면 정지한다. 정상 범위 안에서는 보정 한계로 목표를 제한하며, 경계 근처에서 이미 조금 벗어난 경우 현재 위치보다 더 범위 밖으로 움직이는 목표를 만들지 않는다. 선택된 관절에만 `Goal_Position`을 전송하며, 입력 해제 시 움직이던 관절의 실측 위치를 목표로 기록한다. 위치 목표가 지속적으로 존재하더라도 실측 위치에 재기준화하므로 이전 목표를 계속 누적하는 흐름을 방지한다.

**Trade-off.** 실측 피드백을 기준으로 목표를 생성하여 네트워크 입력과 서보 추종 오차의 누적을 줄인다. 해당 방식의 위치 갱신 속도는 시리얼 읽기·쓰기 지연과 모터 하중에 의존한다. `raw_speed`는 모터 레지스터 설정이며 물리 각속도 보장값은 아니다.

### Automatic return to calibration center

관련 코드 · [`return_pose()`](../src/lekiwi_control_center/controller.py#L336), [`return_stall()`](../src/lekiwi_control_center/controller.py#L373)

보정 파일의 공칭 중앙 엔코더 값(2047틱)을 해당 관절의 정규화 각도로 환산해 목표를 결정한다. `return_pose`가 수신되면 오차가 0.3°를 넘는 팔 다섯 관절을 동시에 선택하고 700 raw(70%)로 복귀한다. 그리퍼는 해당 목표 집합에서 제외된다. 조그와 같은 실측 위치 기반 경로를 사용하며 복귀의 앞보기 거리는 최대 8°다.

추종 감시는 명령 방향으로 실측 위치가 0.12단위 이상 변하면 관측 시계를 갱신한다. 일반 조그에서 목표와 현재 위치의 차이가 0.5단위 이상이고 0.5초간 충분한 진전이 없으면 정지한다. 자동 복귀는 0.3° 오차 및 1.25초 제한을 사용하며 지연 축을 단독으로 한 차례 재시도한다. 반복 지연 시 활성 목표를 제거하고 해당 관절을 기록한다.

## 6. Calibration persistence and recovery

![Calibration persistence and recovery](diagrams/calibration-recovery.svg)

관련 코드 · [`Pi.calibration()`](../src/lekiwi_control_center/device.py#L301), [`save_calibration_file()`](../src/lekiwi_control_center/calibration.py#L91)

캘리브레이션은 Raspberry Pi의 JSON 파일과 각 모터 EEPROM 두 곳에 보정 데이터를 남긴다. 파일 쓰기만 성공하더라도 실제 모터와 보정값이 다르면 정상 조작을 허용할 수 없다. `Pi.calibration()`과 `CalibrationSession`은 이 상태를 연결한다.

```mermaid
stateDiagram-v2
    [*] --> Ready
    Ready --> Center: start / snapshot saved
    Center --> RangeReady: middle / write homing offsets
    RangeReady --> Sampling: ranges_start
    Sampling --> Sampling: read encoder and extend min/max
    Sampling --> Saving: finish / valid ranges
    Saving --> Ready: EEPROM and JSON agree
    Center --> Restoring: cancel / failure
    RangeReady --> Restoring: cancel / failure
    Sampling --> Restoring: cancel / failure
    Saving --> Restoring: write failure
    Restoring --> Ready: restored values verified
    Restoring --> RecoveryRequired: mismatch or recovery failure
    Saving --> RecoveryRequired: readback mismatch
    RecoveryRequired --> Center: restart and explicit recovery start
```

1. 시작 시 팔 토크 OFF를 확인하고 EEPROM 보정 스냅샷을 `<robot-id>.restore`에 저장한다. 기존 복구 표시가 있으면 스냅샷을 모터에 적용하고 readback을 확인한다.
2. 사용자가 중앙 자세를 확정하면 `set_half_turn_homings()`로 homing offset을 기록한다. 이후 범위 측정을 시작해 각 관절의 엔코더 최솟값·최댓값을 수집한다. 손목 회전 및 바퀴는 전 회전 범위(0–4095)를 사용한다.
3. 충분한 가동 범위와 중앙 포함 여부를 확인한 후 EEPROM에 보정값을 기록한다. JSON은 임시 파일 작성 → `fsync` → 기존 파일 백업 → `os.replace` → 디렉터리 `fsync` 순서로 영속화한다.
4. 저장된 JSON과 EEPROM을 대조한 뒤 일치할 때 복구 표시 파일을 제거한다. 취소 및 저장 오류 시 이전 스냅샷 복구를 시도하며, 불일치·복구 실패 시 표시 파일을 보존한다.

EEPROM 쓰기와 파일 교체를 하나의 원자적 연산으로 묶을 수 없으므로 `restore` 표시와 재확인 절차를 사용한다. 시작 시 보정 파일이 없거나 복구 표시가 남아 있거나 모터 기록과 일치하지 않으면 팔 조작을 잠근다. 기존 베이스 주행은 팔 보정과 별도 경로를 사용한다.

## 7. Fault handling and operational observability

| 장애 | 프로그램 동작 |
|---|---|
| 연결 지연·중복 제어 | 타임스탬프 검사 및 단일 세션 제어권으로 명령 거부·정지 |
| 버스 읽기 실패 | 관절 위치 읽기 명령 1회 복구 재시도 후 오류 처리 |
| 모터 속도 쓰기/읽기 불일치 | 이전 속도값 복구 시도, 실패 시 `fault` 유지 |
| 추종 지연 | 활성 축을 실측 위치로 고정하고 정지, 복귀는 지연 축 단독 재시도 |
| 장치 예외 | 활성 목표 정지, 베이스 속도 0 및 토크 해제 시도, 진행 중 보정 취소 |
| 보정 데이터 불일치 | 팔 조작 차단 및 복구 표시 유지 |

관리 화면은 대기 모드에서 모터 토크, 응답 여부, 전압·온도, CPU 온도를 조회한다. `Health.events`는 최근 12개 제어 이벤트를 메모리에 유지하며 `logging`을 통해 systemd journal에도 기록한다. 모터 읽기 결과와 기대 토크 상태가 일치하지 않으면 오류로 전이한다.

운영 범위는 지정된 AP와 단일 사용자 세션이다. Origin 검사와 타임스탬프 검사는 명령 경계를 제공하며 AP 접근 제한에 의존한다. 장애물 및 자체 충돌 판단, 모터 하중 기반 충돌 감지, 하드 실시간 제어는 별도 시스템 영역이다.
