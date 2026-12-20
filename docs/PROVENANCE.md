# Source Attribution

LeKiwi Control Center는 기존 Physical Labs 및 LeRobot 로봇 제어 기능을 Raspberry Pi의 모바일 웹 제어 서버에 통합한 프로젝트다. 기존 Physical Labs 코드의 프로젝트 공개 허락을 Roboseasy 대표에게 받았다.

| 구성 | 출처 및 통합 범위 |
|---|---|
| 팔로워 캘리브레이션 | `roboseasy/lekiwi_pc_agent`의 `calibration.py` (참조 커밋 `48f298c71dd54277e8086a58300703ffee1dbb8e`) 기반. 모바일 보정 단계와 서버 복구 상태에 통합 |
| 관절 조그 | Physical Labs 0.0.15의 `EEF_LEKIWI_PY` 기반 실측 위치 조그·정지 프리미티브 |
| 모터 드라이버 | LeRobot 0.6.0 `FeetechMotorsBus` 및 LeKiwi 모터 구성 API |
| 옴니휠 변환 | XLeRobot 5.0.0 및 LeRobot LeKiwi 차체 속도 변환 기반 |
| 제어센터 구현 | 모바일 입력 처리, 서버 세션·제어 상태, 조작 모드, 장치 어댑터, 초기 자세 복귀, 진단 및 Raspberry Pi 서비스 통합 |

재사용 소스의 권리는 각 권리자에게 있으며 이 프로젝트에는 별도의 오픈소스 라이선스를 부여하지 않았다.
