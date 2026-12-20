# 르키위 제어센터 (LeKiwi Control Center)

**스마트폰으로 이동로봇과 로봇팔을 조작하는 웹 제어센터입니다.**

르키위는 전후좌우 이동이 가능한 3륜 모바일 베이스와 SO-101 로봇팔로 구성된 로봇입니다. 스마트폰을 로봇이 제공하는 Wi-Fi에 연결하면 별도의 앱 설치 없이 브라우저에서 로봇을 조작할 수 있습니다. 제어센터는 로봇에 탑재된 라즈베리파이에서 실행됩니다.

`Python` · `JavaScript` · `WebSocket` · `Raspberry Pi` · `LeRobot`

## 1. 시스템 구성

![르키위 제어센터의 전체 구조](docs/diagrams/system-architecture.svg)

스마트폰은 사용자의 입력을 전달하고, 라즈베리파이는 입력을 바퀴와 로봇팔의 모터 명령으로 변환합니다. 모터가 반환하는 실제 위치와 상태는 다시 스마트폰 화면에 표시됩니다.

## 2. 주요 기능

| 기능 | 설명 |
|---|---|
| 수동 주행 | 조이스틱으로 전후좌우 이동과 회전 |
| 캘리브레이션 | 로봇팔의 중앙 자세와 관절별 가동 범위 설정 |
| 로봇팔 조작 | 엔드이펙터 탭의 관절 버튼·슬라이더, 또는 로봇팔 제어 탭의 조이스틱으로 자세 조작 |
| 초기 자세 복귀 | 그리퍼 상태를 유지하며 팔 다섯 관절을 보정 중앙 자세로 자동 복귀 |
| 장비 관리 | 모터 응답, 토크, 온도·전압 및 최근 제어 기록 확인 |

## 3. 제어 방식

![조이스틱 입력에서 모터 제어까지의 과정](docs/diagrams/control-flow.svg)

- **명령 전달** — 스마트폰과 라즈베리파이는 WebSocket으로 명령과 현재 상태를 교환합니다.
- **모터 제어** — 서버는 실제 관절 위치를 확인하고 속도 설정 및 보정 범위 안에서 다음 목표를 계산합니다. 주행 입력은 세 바퀴의 회전 속도로 변환합니다.
- **정지 처리** — 조작 입력이 끊기거나 연결이 종료되면 이동 명령을 정지합니다. 팔은 낙하 위험을 줄이기 위해 현재 위치의 토크를 유지할 수 있습니다.

## 4. 주요 설계 문제와 해결

| 문제 | 구현한 해결 방식 |
|---|---|
| 여러 기기가 동시에 로봇을 조작하는 경우 | 한 기기에만 제어권을 부여하고 모터 접근을 순차 처리 |
| 통신이 지연되거나 끊기는 경우 | 오래된 명령을 폐기하고 입력·연결 시간 제한으로 정지 |
| 로봇팔이 목표 위치를 정확히 따라가지 못하는 경우 | 실제 관절 위치를 반복해서 읽고 목표를 갱신하며 추종 지연 감지 |
| 캘리브레이션 저장이 중간에 실패하는 경우 | 이전 보정값을 보관하고 모터와 저장 파일의 일치 여부 확인 |

이 프로젝트에서는 기존 Physical Labs의 캘리브레이션과 관절 제어 방식을 모바일 웹 환경에 통합했습니다. 모터 드라이버는 LeRobot을 사용하고, 제어센터는 사용자 입력, 명령 처리, 제어권 및 장비 상태 관리를 담당합니다.

## 5. 코드 구성과 상세 문서

| 구성 | 주요 코드 |
|---|---|
| 웹 화면과 통신 | [`web/`](src/lekiwi_control_center/web), [`server.py`](src/lekiwi_control_center/server.py) |
| 로봇 제어 | [`controller.py`](src/lekiwi_control_center/controller.py), [`wheels.py`](src/lekiwi_control_center/wheels.py), [`joint_jog.py`](src/lekiwi_control_center/joint_jog.py) |
| 모터 연동과 보정 | [`device.py`](src/lekiwi_control_center/device.py), [`calibration.py`](src/lekiwi_control_center/calibration.py) |
| 실행과 장비 관리 | [`cli.py`](src/lekiwi_control_center/cli.py), [`health.py`](src/lekiwi_control_center/health.py), [`install_pi.py`](src/lekiwi_control_center/install_pi.py) |

- [상세 아키텍처와 제어 설계](docs/ARCHITECTURE.md) — 통신, 동시성, 모터 제어 계산, 보정 및 장애 복구
- [라즈베리파이 설치 및 운영](docs/DEPLOYMENT.md) — 실행 환경과 systemd 서비스 구성
- [기존 코드 활용 범위](docs/PROVENANCE.md) — Physical Labs 및 LeRobot 연동 범위
