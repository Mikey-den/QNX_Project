# Raspbot 웹 대시보드 (team10)

Raspberry Pi 5 + QNX 8.0 Raspbot을 노트북 브라우저에서 모니터링하고 조작하는 단일 C 서버입니다. 외부 라이브러리는 쓰지 않습니다.
주소는 **http://192.168.137.2:8080/** 입니다.

## 파일

| 파일 | 내용 |
|---|---|
| `robot.h` | 모듈 간 공용 선언, **스레드 우선순위 표** |
| `main.c` | 인자 처리, WebSocket 명령 처리, 10Hz 상태 방송, 500ms watchdog, Ctrl+C 시 정지 |
| `motor.c` | I2C 전용 스레드 (모터/서보). `devctl`에 `TimerTimeout` 100ms 적용 |
| `sensors.c` | GPIO(초음파, 라인 4ch, 부저), `vcgencmd` 전원 상태. **핀 번호는 파일 상단 `#define`에 있음** |
| `camera.c` | QNX Camera API 뷰파인더 콜백 → 320px로 축소 → JPEG(`libturbojpeg`를 dlopen으로 로드) → WebSocket |
| `web.c` | 최소 HTTP + WebSocket 서버 (SHA-1/Base64 직접 구현) |
| `dashboard.html` | 대시보드 단일 파일 (CDN 없음). 서버가 요청마다 파일을 읽으므로 **수정 후 새로고침만 하면 됩니다** |
| `Makefile` | 파이 gcc용 / PC qcc용 |

## 빌드

### A. PC에서 크로스 컴파일 (권장, 카메라 포함)
Git Bash에서:
```bash
cd /c/team10_final_2026/dashboard
source /c/Users/limki/qnx800/qnxsdp-env.sh
make CC="qcc -Vgcc_ntoaarch64le"
```

### B. 파이에서 직접 gcc
파이에는 `hw/i2c.h`는 있지만 **카메라 헤더(`camera/*.h`)가 없습니다.** 라이브러리(`libcamapi.so`)는 있습니다.
- 카메라까지 빌드하려면 PC SDK의 헤더를 파이에 한 번 복사합니다.
  ```powershell
  ssh -m hmac-sha2-512 qnxuser@192.168.137.2 "mkdir -p dashboard/include"
  ```
  ```powershell
  scp -r -o MACs=hmac-sha2-512 C:\Users\limki\qnx800\target\qnx\usr\include\camera qnxuser@192.168.137.2:dashboard/include/
  ```
  그다음 파이에서 `cd ~/dashboard && make -f Makefile.pi` 를 실행합니다.
- 헤더 없이 빌드하려면 `make -f Makefile.pi CAMERA=0` 을 씁니다. 카메라 기능만 꺼지고 나머지는 동작합니다.

직접 명령으로 빌드: `gcc -O2 -Wall -std=gnu11 -I./include -o raspbot_dash main.c motor.c sensors.c camera.c web.c monitor.c -lsocket -lcamapi`

> 12-12: 이 폴더도 다른 프로세스처럼 **Momentics C 프로젝트**가 됨. PC 에서는 `make` (또는 Momentics Build) → `aarch64/o-le-g/raspbot_dash_g` 를 파이 `~/dashboard/raspbot_dash` 로 올림.
> 파이에서 직접 빌드할 때는 위의 `make` 대신 `make -f Makefile.pi` (`CAMERA=0` 도 같음).

## 파이로 복사

PowerShell에서 (`dashboard` 폴더 기준):
```powershell
ssh -m hmac-sha2-512 qnxuser@192.168.137.2 "mkdir -p dashboard"
```
```powershell
scp -o MACs=hmac-sha2-512 raspbot_dash dashboard.html qnxuser@192.168.137.2:dashboard/
```
파이에서 빌드하는 경우에는 바이너리 대신 `*.c *.h Makefile.pi dashboard.html`을 복사합니다.

## 실행

```powershell
ssh -m hmac-sha2-512 qnxuser@192.168.137.2
```
```bash
cd ~/dashboard
chmod +x raspbot_dash
./raspbot_dash            # 전체 기능
./raspbot_dash -n         # dry-run: I2C를 쓰지 않음 (화면/명령 경로만 확인)
./raspbot_dash -c         # 카메라 끔
./raspbot_dash -u 1       # 카메라 유닛 선택 (1 = 컬러바 시뮬레이터, 기본 3 = CAM/DISP0)
./raspbot_dash -M         # 모니터 모드: 하드웨어를 직접 안 쓰고 자율주행 프로세스 상태 보기 + 켜기/출발/정지/끄기 버튼
./raspbot_dash -p 8081 -w /path/dashboard.html
```
실행한 뒤 노트북 브라우저에서 **http://192.168.137.2:8080/** 을 엽니다. `Ctrl+C`로 끄면 정지 명령을 보낸 다음 종료합니다.
백그라운드로 돌리려면 `./raspbot_dash > run.log 2>&1 &` 로 실행하고, 끌 때는 `slay -f raspbot_dash` 를 씁니다.

모니터 모드(`-M`) 카드 (12-11):
- **카메라 각도** — 저장하면 `~/rb/camera.conf` (다음 켜기부터 적용).
- **코너 주행 설정** — 진입 지연 `CDELAY`, 코너 감속 `KS`, 보는 거리 `LOOKF`, 최대 조향 `SMAX`, 코너 속도 `CSPEED`(코너가 보이면 이 속도 기준, 기본 85, 속도 칸 이상이면 효과 없음). 저장하면 `~/rb/lane.conf`, **자율주행 끄고 다시 켜야 적용** (run_track.sh 가 켤 때 읽음). 'v1 값 넣기' = 150 / 0.4 / 0.40 / 0.5 / 85.
- **장애물 회피 설정** — 시작 거리, 회피 속도, ① 왼쪽 꺾기 / ② 오른쪽(일직선) / ④ 오른쪽(복귀) / ⑤ 왼쪽(일직선) 의 각도·시간, ③ 직진 시간(0 = 없음). 저장하면 `~/rb/avoid.conf` 에 쓰고 decision_service 가 1초 안에 적용 (자율주행을 다시 켤 필요 없음). 조향 칸은 각도 ÷ (1.5 × 속도 × 시간초) 계산값 — '1.00 최대!' 면 그 각도까지 못 꺾음.
- 모니터 모드 다시 띄우기: `slay -f raspbot_dash; cd ~/dashboard && nohup ./raspbot_dash -M -R /data/home/qnxuser/rb > /tmp/raspbot_dash.log 2>&1 < /dev/null &`

curl로 확인: `curl http://192.168.137.2:8080/status` (상태 JSON)

스레드 우선순위 확인: `pidin -p raspbot_dash -F "%b %h %p %J"`

## 조작

| 입력 | 동작 |
|---|---|
| `W` `A` `S` `D` / 방향키 / 화면 버튼 | 누르고 있는 동안 100ms마다 `move` 전송. W+A/D를 같이 누르면 곡선 주행(회전비 슬라이더), A/D만 누르면 제자리 회전 |
| `Space` | 비상정지(래치). 버튼을 다시 클릭해야 해제 |
| `B` (누르고 있기) | 부저. 서버가 3초 뒤 자동으로 끔 |
| 슬라이더 | 속도 0~255, 팬(서보 1), 틸트(서보 2) |

**안전장치:** 서버는 500ms 동안 `move`가 없으면 정지합니다(watchdog). 브라우저 연결이 모두 끊기거나 탭이 포커스를 잃어도 정지합니다. I2C는 별도 스레드에서만 다루므로 I2C가 멈춰도 웹서버는 계속 동작하고, 상단에 "I2C 응답 없음"이 표시됩니다.

## WebSocket 프로토콜 (`/ws`)

브라우저 → 서버 (텍스트 JSON)
```json
{"cmd":"move","l":120,"r":-120}     // -255~255, 부호 = 방향
{"cmd":"stop"}
{"cmd":"servo","id":1,"angle":90}   // id 1=팬 2=틸트, 0~180
{"cmd":"buzzer","on":true}
```
서버 → 브라우저
- 텍스트, 10Hz: `{ultrasonic_cm, line[4], line_raw[4], motor{l_dir,l_spd,r_dir,r_spd}, motor_cmd{...}, servo{pan,tilt}, power{throttled, under_voltage, ext5v, core_v, temp_c, ...}, camera_ok, camera{...}, i2c{...}, watchdog{...}}`
- 바이너리, 카메라: `[type(1=JPEG,2=RGB888), 0, w(LE16), h(LE16), 0, 0]` + payload

## 단계별 테스트 순서

### 0. 화면만 확인 (안전)
`./raspbot_dash -n -c` 로 실행하고 브라우저에서 엽니다. W를 눌렀을 때 바퀴 게이지가 움직이고, 키를 떼거나 0.5초가 지나면 0으로 돌아오는지 확인합니다. 상단 배지는 "I2C dry-run"으로 표시됩니다.

### 1. 모터만
1. **바퀴를 바닥에서 띄웁니다** (상자 위에 올리기).
2. 파이에서 `sudo gpio-rp1 get 3` 을 실행해 `level=1`인지 확인합니다. SCL이 0이면 I2C를 쓰지 마세요. 드라이버가 멈춰서 재부팅해야 합니다.
3. `./raspbot_dash -c` 로 실행합니다. 상단 배지가 **I2C OK**이고 "I2C 전송/오류"가 `1 / 0`이면 시작 시 보낸 정지 명령이 성공한 것입니다.
4. 속도 슬라이더를 60 정도로 내리고 W를 짧게 누릅니다. 양쪽 바퀴가 전진 방향으로 도는지 확인하고, S, A, D 순서로 확인합니다.
5. 방향이 반대면 `motor.c`/`main.c`가 아니라 **배선이나 `dashboard.html`의 `drive()`** 부호를 바꿉니다.
6. 키를 누른 채로 브라우저 탭을 닫았을 때 즉시 멈추는지 확인합니다(연결 끊김 정지). 서버 로그에 `[watchdog]`이나 `모든 브라우저 연결 끊김`이 찍힙니다.
7. **서보 (미검증):** 팬/틸트 슬라이더를 천천히 움직여 봅니다. 팬과 틸트가 반대로 움직이면 `motor.c`의 `SERVO_PAN_ID`/`SERVO_TILT_ID`를 바꿉니다. 아예 안 움직이면 "서보 팬/틸트 (전송 성공)" 칸에 값이 찍히는지 봅니다. 값이 찍히면 I2C 전송은 성공했고 레지스터나 ID가 다른 것입니다.

### 2. 센서
- **라인센서:** 반드시 **차를 바닥에 내려놓고** 확인합니다. 바퀴를 띄우면 바닥 반사가 없어서 4칸 모두 `1`(검정)로 고정됩니다. 그다음 검은 테이프 위/아래로 움직여 X1~X4 칸이 검게 바뀌는지 봅니다. 센서 기판의 LED가 같이 켜지고 꺼지는지도 확인하고, 반응이 둔하면 센서 기판의 가변저항으로 감도를 조절합니다. 반대로 나오면 `sensors.c`의 `LINE_BLACK_LEVEL`을 `0`으로 바꿉니다. 칸 순서가 실제 위치와 다르면 `PIN_LINE_X1..X4`를 바꿉니다.
- **초음파:** 손을 10~50cm에서 움직여 값과 막대가 따라오는지 확인합니다. 3회 중앙값 필터가 있습니다. 계속 `--`이면 `sudo gpio-rp1 get 23,24`로 핀 상태를 확인합니다.
- **부저:** `B`를 누르고 있습니다. 소리가 안 나면 `PIN_BUZZER`/`BUZZER_ON_LEVEL`을 확인합니다.
- **전원:** 5V 입력이 4.8V 아래로 떨어지거나 `get_throttled`의 저전압 비트가 켜지면 빨간색으로 표시됩니다.

### 3. 카메라
카메라 유닛 번호는 `/etc/config/sensor/sensor_rpi5.conf`의 `SENSOR_UNIT_n`과 같고, `/dev/sensor/cameraN`으로 나타납니다. `-u N`으로 고릅니다.

| 유닛 | 내용 |
|---|---|
| 1 | **시뮬레이터 (컬러바 테스트 패턴)** |
| 2 | 파일 재생 |
| 3 (기본값) | IMX708, `/dev/i2c6` = **CAM/DISP0** 포트 |
| 4 | IMX708, `/dev/i2c4` = CAM/DISP1 포트 |
| 5 | USB 카메라 |

- **현재 상태 (2026-11-25): 동작합니다.** CAM/DISP0에 **IMX708(Camera Module 3)**를 꽂고 재부팅한 뒤, 유닛 3으로 실제 영상이 나옵니다(2304×1296 NV12 → 320×180 JPEG, 10fps).
- 센서 서비스는 **부팅할 때만** 카메라를 찾습니다. 카메라를 바꾸거나 다시 꽂았으면 재부팅해야 `/dev/sensor/camera3`이 생깁니다.
- 처음 꽂혀 있던 카메라는 **OV5647**(칩 ID `0x5647`)이었습니다. 이 QNX 이미지의 CSI 카메라 드라이버는 **IMX708용 하나뿐**이라 OV5647은 인식되지 않습니다. 이때 화면에는 "`/dev/sensor/camera3` 없음"이 표시됩니다.
- 예전에 보이던 컬러바는 서버가 유닛 1(시뮬레이터)을 열었기 때문이었습니다. 파이프라인 확인용으로는 `-u 1`로 그대로 볼 수 있습니다. 색 순서(흰-노-청록-초-자홍-빨-파)가 정확하므로 YUYV→RGB 변환은 맞습니다.
- 해결 방법:
  1. **Camera Module 3(IMX708)로 교체**합니다. CAM/DISP0에 꽂으면 코드 수정 없이 유닛 3으로 동작합니다.
  2. **USB 카메라**를 씁니다(`libusb_external_camera.so`가 있음). 꽂은 뒤 `ls /dev/sensor`로 생긴 번호를 확인하고 `-u 5`처럼 실행합니다.
  3. OV5647용 QNX 센서 드라이버를 직접 작성합니다. 센서 초기화와 ISP 튜닝까지 필요해서 작업량이 큽니다.
- 색의 빨강과 파랑이 바뀌어 보이면 `camera.c`의 `CAM_SWAP_RB`를 `1`로 바꿉니다.
- 카메라가 실패해도 다른 기능은 계속 동작하고, 서버가 5초마다 다시 시도합니다.

## 확인된 사실 / 미확인 항목

| 항목 | 상태 |
|---|---|
| GPIO 방식 | ✅ `rpi_gpio` 리소스 매니저의 텍스트 인터페이스 `/dev/gpio/N` (`in`/`out`/`on`/`off` 쓰기, `0`/`1` 읽기). **같은 fd로 다시 읽을 때는 `lseek(0)`가 필수입니다** (`pread`의 offset을 무시함) |
| 핀 번호 | ✅ 라인 4ch(22/27/17/4)와 초음파(23/24) 값 읽힘 · ❓ 부저 GPIO12 미확인 |
| I2C 모터 정지 명령 | ✅ 전송 성공 (`tx 1 / err 0`) · ❓ 실제 주행 방향은 1단계에서 확인 |
| 서보 `[0x03, id, angle]` | ✅ I2C로 직접 보내서 카메라 서보가 움직이는 것 확인 · ❓ 팬/틸트 ID 매핑 |
| 카메라 | ✅ CAM/DISP0의 IMX708로 교체 후 유닛 3에서 실제 영상 확인 (OV5647은 드라이버 없음) |
| JPEG | ✅ 파이의 `/usr/lib/libturbojpeg.so.0`을 dlopen으로 사용 (헤더 불필요) |
| 배터리 전압 | ❓ 확장보드 측정 방법 모름 → Pi `EXT5V`와 `get_throttled`로 대체 |
