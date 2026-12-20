# Raspberry Pi 배포 및 장애 대응

## 준비 환경

- Linux Raspberry Pi 환경 및 Python 3.12
- LeKiwi용 LeRobot 0.6.0, Feetech 드라이버 및 해당 장비와 일치하는 보정 파일
- systemd, iproute2, psmisc, 일반 실행 계정의 시리얼 장치 접근 권한
- IPv4가 할당된 신뢰된 전용 Wi-Fi AP

설치 과정에서 물리 장비를 조작하지 않는다. 장비 상태를 먼저 확인한 뒤 현장 담당자가 다음 절차를 수행한다. 별도 TLS나 인증이 없는 AP 방식이므로 승인된 기기만 연결할 수 있도록 네트워크를 격리하고, 장비 전원 차단 수단을 확보한다. 팔 지지 및 바퀴가 예기치 않게 움직여도 문제가 생기지 않는 상태에서 시작한다.

## 1. 패키지 및 실행 전 점검

전용 가상환경에서 다음을 실행한다. Pi에 기존 설치된 모터 드라이버 버전과 일치하는지 먼저 확인한다.

```bash
python -m pip install -e .
python -m pip check
python -m unittest discover -s tests -v
ip -4 addr show
ls -l /dev/serial/by-id/
```

아래 값은 해당 장비의 실제 주소, 시리얼 경로 및 보정 ID로 지정한다.

```bash
AP=AP_IP
IFACE=AP_INTERFACE
SERIAL=SERIAL_PORT
ROBOT=ROBOT_ID
```

모터 포트에 다른 제어 프로세스가 연결돼 있으면 중지한 뒤 상태를 확인한다. 임의로 종료하거나 다른 로봇의 보정값을 사용하지 않는다.

```bash
sudo fuser -v "$SERIAL"
```

## 2. 단계별 접속 검증

먼저 읽기 전용 장치 상태 점검 모드를 실행한다.

```bash
python -m lekiwi_control_center --host "$AP" --interface "$IFACE" \
  --serial "$SERIAL" --robot-id "$ROBOT" --probe
```

이 모드는 장치 연결과 상태 조회를 수행한 뒤 버스를 닫는다. 초기 토크 상태나 보정 파일에 문제가 있으면 실행을 중단한다. 시작 전 포트 점검은 권한·점유 확인을 포함하지만 기존 프로세스나 하드웨어 장애로 인한 경쟁 가능성을 완전히 배제하지는 못한다.

읽기 전용 점검 후 실기 모드로 실행한다.

```bash
python -m lekiwi_control_center --host "$AP" --interface "$IFACE" \
  --serial "$SERIAL" --robot-id "$ROBOT"
```

대기 화면과 진단 탭의 장치 응답, 캘리브레이션 상태, 토크 및 모터 상태가 실제 장비와 일치하는지 확인한다. 전압과 온도 표시는 모터 레지스터 기반이며 배터리 잔량 또는 별도 센서로 검증한 측정치가 아니다.

### 저속 실기 수용 시험

1. 팔이 지지되어 있는 상태에서 보정 시작 가능 여부를 확인한다.
2. 보정이 필요하면 토크 OFF, 중앙 자세 확정, 범위 측정 시작, 각 관절의 물리적 움직임 범위 측정 및 저장 순서로 진행한다.
3. 모터 9개의 상태와 보정 파일·모터 일치 여부를 확인한다.
4. 속도를 낮춘 상태로 수동 주행, 관절 제어, 손목 슬라이더, 두 조이스틱의 각 양방향 및 그리퍼 열기·닫기를 검증한다.
5. 중앙 자세 복귀는 고정 70%로 움직이므로 주변 여유 공간과 전원 차단 준비를 확인한 후 별도로 검증한다. 그리퍼 상태와 다섯 관절의 실제 추종을 기록한다.
6. 손가락을 뗐을 때의 정지, 화면 잠금, AP 단절 및 재접속 후 대기 상태를 확인한 뒤 지상 주행 여부를 판단한다.

실기 조작 중 통신 및 정지 상태에 이상이 나타나면 소프트웨어 상태만으로 정지 여부를 추정하지 않고 물리적으로 장비를 안전한 상태에 둔다.

## 3. systemd 서비스

수동 서버를 종료하고 장치 점유가 해제된 상태에서 유닛을 미리 생성한다.

```bash
python -m lekiwi_control_center.install_pi --host "$AP" --interface "$IFACE" \
  --serial "$SERIAL" --robot-id "$ROBOT"
```

미리보기에서 실행 경로, 계정, 장치 경로 및 네트워크 정보를 검토한다. 기존 서비스를 강제로 덮어쓰는 방식은 제공하지 않는다. 기존 유닛의 백업과 장치 상태 확인을 완료한 뒤 신규 설치가 필요한 경우 다음 명령을 사용한다.

```bash
python -m lekiwi_control_center.install_pi --host "$AP" --interface "$IFACE" \
  --serial "$SERIAL" --robot-id "$ROBOT" --install
```

이후 수용 시험을 수행할 현장에서 서비스 시작과 자동 실행을 각각 설정한다.

```bash
sudo systemctl start lekiwi-center
systemctl status lekiwi-center
journalctl -u lekiwi-center -b -n 80 --no-pager
sudo systemctl enable lekiwi-center
```

서비스가 비정상 종료되면 systemd 설정에 따라 재시도를 수행한다. 재시작 후 조작권을 자동으로 재개하지 않으며 기존 토크가 켜져 있는 상태에서는 초기화가 거부될 수 있다. 로그는 운영 환경의 journald 보존 설정을 따른다.

## 4. 실패 시 대응과 원복

| 증상 | 확인 절차 |
|---|---|
| 접속 불가 | AP 주소, 수신 포트, 서비스 시작 오류, 다른 프로세스의 장치 점유 확인 |
| 두 클라이언트 접속 | 현재 제어권자가 정상 종료했는지 확인 |
| 토크·모터 응답 오류 | 팔 지지와 물리적 정지 상태 확보 후 전원·케이블·모터 ID·장치 점유 확인 |
| 보정 중단 | 기체별 `.json`, `.restore`, `.bak` 보존, 실제 EEPROM 상태와 함께 복구 확인 |
| 시작 반복 실패 | journald 오류 원인 확인, 원인 해결 후 수동 재시작 |

원복 시에는 물리적 정지와 팔 지지 여부, 현재 토크를 먼저 확인한다. 신규 서비스를 중지하고 장치 점유가 해제된 상태에서 백업된 이전 유닛 및 배포본을 사용한다. 이전 서비스가 실행되는 환경과 보정 파일의 일치 여부를 재확인한다. 보정 파일만 되돌렸다고 모터 EEPROM도 되돌아갔다고 판단할 수 없다.

권장 운영 기록 항목은 배포 커밋·배포본 해시, 실행 환경, 장치별 ID, 보정 파일 백업, 토크 확인, 사용자 제어권, 저속 방향과 물리적 정지 검증 결과다.
