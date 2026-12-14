# Raspberry Pi 5 (QNX 8.0) 접속·환경 정리 — team10

## 1. 네트워크
| 항목 | 값 |
|---|---|
| PC 쪽 랜 어댑터 | `이더넷 2` — 수동 IP `192.168.137.1`, 서브넷 `255.255.255.0` |
| Pi 주소 | `192.168.137.2` (Pi의 `/usr/etc/dhcpcd/dhcpcd.conf`에 `interface genet0` / `static ip_address=192.168.137.2/24`) |
| 확인 | `ping 192.168.137.2` |

## 2. 계정 / 비밀번호 (QNX 퀵스타트 이미지 기본값)
| 용도 | 계정 | 비밀번호 |
|---|---|---|
| SSH 로그인 | `qnxuser` | `qnxuser` |
| root 권한 | `sudo` 사용 (qnxuser는 비밀번호 없이 sudo 가능) / `sudo -i`로 root 셸 | — |
| VNC | — | `qnxuser` |

- SSH로 **root 직접 로그인은 안 됨**(비밀번호·키 모두 거부). qnxuser로 들어가서 `sudo`를 쓸 것.
- qnxuser는 `i2c`, `gpio`, `sensor`, `spi` 그룹에 속해 있어서 `/dev/i2c1`, `/dev/gpio/*`, 카메라는 sudo 없이도 접근 가능.

## 3. SSH 접속 방법 (Windows)
**Windows 기본 ssh(OpenSSH 9.5)는 이 Pi에서 `Corrupted MAC on input` 오류가 남.** Git에 들어 있는 ssh를 쓸 것.

```powershell
& "C:\Program Files\Git\usr\bin\ssh.exe" qnxuser@192.168.137.2
```
Git Bash에서는 그냥 `ssh qnxuser@192.168.137.2`.

- Pi의 sshd는 암호화 방식으로 `aes128-ctr / aes192-ctr / aes256-ctr`만 받음. (`aes256-gcm`은 안 됨)
- 비밀번호를 여러 번 틀리면 sshd가 그 PC를 잠시 차단함(`Connection closed by ... port 22`). 1~2분 기다렸다 다시 시도.

### 키 로그인 (비밀번호 없이 접속)
이 PC에는 이미 키가 등록되어 있음: `C:\Users\limki\.ssh\id_ed25519` → Pi의 qnxuser `~/.ssh/authorized_keys`.

다른 PC에서 새로 등록하려면:
```bash
ssh-keygen -t ed25519            # 키가 없을 때만
cat ~/.ssh/id_ed25519.pub | ssh qnxuser@192.168.137.2 "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
```
(Git Bash에서 실행, 비밀번호 `qnxuser` 입력)

## 4. 파일 전송 / 실행
```bash
scp ./myprog qnxuser@192.168.137.2:/tmp/
ssh qnxuser@192.168.137.2 "chmod +x /tmp/myprog && /tmp/myprog"
```
- Momentics에서는 Target Navigator → New QNX Target → `192.168.137.2`. 실행 위치 기본값은 타깃의 `/tmp`.
- 재부팅: `sudo shutdown` (기본값이 재부팅) 또는 `sudo shutdown -S reboot`
- 전원 끄기(재부팅 안 함): `sudo shutdown -b` ⚠️ 2026-12-02에 이걸 재부팅으로 잘못 써서 파이가 꺼졌음. 다시 켜려면 전원을 뽑았다 꽂아야 함
- 로그 보기: `sudo slog2info`

## 5. 빌드 환경 (PC)
| 항목 | 값 |
|---|---|
| QNX SDP | `C:\Users\limki\qnx800` |
| 환경 설정 | Git Bash: `source /c/Users/limki/qnx800/qnxsdp-env.sh` / cmd: `qnxsdp-env.bat` |
| 컴파일 (명령줄) | `qcc -Vgcc_ntoaarch64le -o prog prog.c` (C++은 `-Vgcc_ntoaarch64le_cxx`) |
| 카메라 API | `#include <camera/camera_api.h>`, `common.mk`에 `LIBS += camapi` |
| RPi5 BSP | `C:\Users\limki\qnx800\bsp\BSP_raspberrypi-bcm2712-rpi5_be-800_SVN1028919_JBN568` |

## 6. Pi 쪽 장치
| 장치 | 경로 / 도구 | 비고 |
|---|---|---|
| 40핀 헤더 I2C (확장보드 MCU) | `/dev/i2c1` (GPIO2 SDA / GPIO3 SCL) | `#include <hw/i2c.h>`, `devctl(DCMD_I2C_SENDRECV ...)` |
| 카메라 I2C | `/dev/i2c4`, `/dev/i2c6` | sensor 서비스가 사용 |
| GPIO | `/dev/gpio/0`~`27`, 디버그 도구 `sudo gpio-rp1 get/set` | `gpio-rp1 get 4` 등 |
| 카메라 | `/dev/sensor/camera1`, `camera2`, 설정 `/etc/config/sensor/sensor_rpi5.conf` | 예제: `camera_example3_viewfinder` |
| Python | `python3` 3.14 (`rpi_gpio` 모듈 있음) | |

**주의:** QNX가 부팅할 때 GPIO7~11을 SPI0로 잡아 둠. IR 장애물 센서(GPIO9, 10)를 쓰려면 GPIO 입력으로 바꿔야 함.

## 7. 확장보드 40핀 배선 (보드 실크스크린 기준)
| 기능 | 40핀 번호 | GPIO (BCM) |
|---|---|---|
| I2C SDA / SCL (MCU: 모터·서보) | 3 / 5 | 2 / 3 |
| 트래킹 X4 / X3 / X2 / X1 | 7 / 11 / 13 / 15 | 4 / 17 / 27 / 22 |
| 초음파 TRIG / ECHO | 16 / 18 | 23 / 24 |
| IR 장애물 XR / XL | 19 / 21 | 10 / 9 |
| 부저 (FM) | 32 | 12 |
| IR 리모컨 수신 | 36 | 16 |

- 40핀 케이블: **양쪽 끝 모두 빨간 선이 40번 핀 쪽**(확장보드의 `5V 5V` 글자 반대편)에 오게 꽂기.

## 8. 현재 하드웨어 상태 (2026-11-25 기준)
- ✅ **모터·카메라 서보:** I2C `/dev/i2c1` 주소 `0x16`으로 정상 동작합니다. SCL = 1입니다.
- ✅ **카메라:** IMX708(Camera Module 3)로 교체했고, CAM/DISP0(`/dev/i2c6`)에서 센서 유닛 3으로 인식됩니다.
  - 카메라가 거꾸로 달려 있어서 영상이 180° 뒤집혀 들어옵니다.
  - 처음 꽂혀 있던 카메라는 OV5647이었는데, QNX 이미지에 드라이버가 없어서 쓸 수 없었습니다.
- ✅ **라인센서 4개, 초음파:** `/dev/gpio/N` 텍스트 인터페이스로 동작합니다. 같은 fd로 다시 읽을 때는 `lseek(0)`가 필요합니다.
- 전체 진행 상황은 [PROGRESS.md](PROGRESS.md)에 있습니다.

### (이전 기록) 2026-11-18
- ✅ 트래킹 센서 4개, 초음파 ECHO, IR 수신기: GPIO로 정상 동작 확인.
- ❌ **확장보드가 I2C SCL을 LOW로 붙잡고 있음** → 모터·서보 제어 불가. (11-25 기준 해결됨)
  - 보드 연결 시: 배터리·스위치 상태와 무관하게 SCL = 0.
  - 보드 분리 시: SCL = 1, Pi I2C 드라이버 정상 (Pi는 문제없음).
  - I2C / OLED 포트에는 아무것도 안 꽂혀 있음 → 확장보드 점검·교체 필요 (조교 문의).
  - SCL이 LOW인 상태에서 I2C 통신을 시도하면 `/dev/i2c1` 드라이버가 멈춤 → 재부팅 필요.
- ❌ **카메라 미인식**: 부팅 로그에서 CSI 두 포트 모두 IMX708 초기화 실패. (원인은 OV5647 카메라였음, 11-25 교체로 해결)
