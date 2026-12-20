# LeKiwi Control Center

[![Control center checks](https://github.com/seungjin-02/LeKiwi-Control-Center/actions/workflows/ci.yml/badge.svg)](https://github.com/seungjin-02/LeKiwi-Control-Center/actions/workflows/ci.yml)

**Raspberry Pi 기반 LeKiwi 이동로봇의 모바일 제어 및 운영 진단 시스템**

LeKiwi의 3륜 옴니휠 베이스와 SO-101 팔로워를 스마트폰 브라우저에서 조작한다. HTTP로 모바일 UI를 제공하고, WebSocket으로 입력 명령과 장치 상태를 교환한다. 제어센터는 명시적인 실기 연결 설정으로 시작하며, 자동화 테스트는 격리된 모의 장치로 실행한다.

이 저장소는 2.0.7 현장 제어센터의 코드를 유지하면서 모듈 책임, 제어 경계, 장애 처리, 테스트 및 재현 절차를 정리한 공개용 프로젝트다. 사용자는 기존 Physical Labs 코드의 프로젝트 공개 허락을 받았다고 확인했으며, 재사용 출처와 기여 범위는 [출처 문서](docs/PROVENANCE.md)에 기록했다.

## 주요 기능

| 기능 | 동작 |
|---|---|
| 수동 주행 | 전후좌우 이동 및 제자리 회전 |
| 팔로워 캘리브레이션 | 중앙 자세 설정, 관절 범위 측정, 보정 저장 및 취소 |
| 관절 제어 | 관절별 버튼 및 슬라이더, 속도 설정, 토크 해제 |
| 로봇팔 조이스틱 | 왼쪽은 어깨 회전·높이, 오른쪽은 팔꿈치·손목 굽힘. 조이스틱별 한 축 고정 |
| 운영 진단 | 연결 상태, 토크, 모터 응답, 온도·전압 및 최근 이벤트 |
| 초기 자세 복귀 | 70% 속도로 팔 다섯 관절을 보정 중앙 자세로 복귀, 그리퍼 유지 |

## 설치 및 실행

Python 3.12와 Raspberry Pi용 LeRobot 0.6.0 환경을 사용한다. 저장소 루트에서 패키지를 설치한다.

```bash
python -m pip install -e .
python -m lekiwi_control_center --help
```

실기 장치의 AP IPv4, 시리얼 포트, 로봇 ID를 확인하고 [배포 및 장애 대응](docs/DEPLOYMENT.md)의 점검 절차를 수행한다. 실행 후 해당 AP에서 `http://<AP-IP>:8080/mobile/`에 접속한다.

## 구조와 설계

```mermaid
flowchart LR
    UI[Mobile Web UI] <-->|HTTP / WebSocket| Transport[Transport]
    Transport --> Controller[Controller]
    Controller --> Motion[Motion / Joint JOG]
    Controller --> Health[Diagnostics]
    Controller -.-> Demo[In-memory test adapter]
    Controller --> Pi[Pi Device adapter]
    Pi --> Bus[LeRobot / Feetech]
    Pi --> Cal[Calibration and recovery]
```

| 경계 | 모듈 |
|---|---|
| 실행과 통신 | `cli.py`, `server.py` |
| 세션 및 상태 전이 | `controller.py` |
| 장치·보정 계층 | `device.py`, `calibration.py` |
| 운동학 및 조그 제어 | `motion.py`, `wheels.py`, `joint_jog.py` |
| 운영 관측 | `health.py` |
| 배포 준비 | `preflight.py`, `install_pi.py` |
| 브라우저 | `web/` |
| 자동화 검증 | `tests/` |

브라우저 입력을 실제 액추에이터 명령으로 바꾸기 전에 단일 제어권, 유효한 조작 모드, 캘리브레이션, 명령 만료, 관절 한계를 확인한다. 버스 접근은 제어 루프와 세션 처리의 공통 잠금으로 직렬화한다. 세부 상태 전이, 오류 경로와 제한 사항은 [아키텍처 문서](docs/ARCHITECTURE.md)에 정리했다.

## 테스트 및 검증 현황

```bash
python -m pip install -e ".[test]"
python -m coverage run -m unittest discover -s tests -v
python -m coverage report --fail-under=80
```

Windows에서 테스트 80개를 실행해 79개 통과, Linux 전용 1개 건너뜀 및 분기 커버리지 84%를 확인했다. 모바일 UI는 로컬 모의 장치로 조작 회귀 검증을 수행했다. 배포본 2.0.7에서 관찰한 결과와 공개용 재구성본의 검증 결과는 [검증 기록](docs/VALIDATION.md)에서 구분한다.

## 실기 운영

실기 연결은 장비, 캘리브레이션 및 드라이버 준비가 필요한 별도 실행 모드다. 사전 점검, 읽기 전용 probe, 토크 확인 및 저속 동작 검증 절차는 [배포 및 장애 대응](docs/DEPLOYMENT.md)을 따른다.

## 문서

- [아키텍처와 제어 프로토콜](docs/ARCHITECTURE.md)
- [검증 근거와 테스트 범위](docs/VALIDATION.md)
- [Raspberry Pi 배포 및 장애 대응](docs/DEPLOYMENT.md)
- [출처, 재구성 범위 및 외부 의존성](docs/PROVENANCE.md)

3D 모델과 사용자용 모바일 데모는 공개판에서 제거했다. 모의 장치 코드는 자동 검증용으로 사용한다.

프로젝트는 신뢰된 전용 AP에서 한 기기가 제어하는 운영 모델을 전제로 한다. 별도의 인증 토큰이나 TLS가 없으며, 네트워크 접근 제한과 물리적 비상 정지가 필요하다.
