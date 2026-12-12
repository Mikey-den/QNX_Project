# 카메라·차선 인식 검증 도구

QNX 8.0 / Raspberry Pi의 실제 Camera API 영상을 확인하고 녹화본으로 차선 인식을 재현하는 독립 실행 도구다. 팀 대시보드를 복사해 Lane 작업 폴더 안에서 확장했다. 공용 `dashboard/`, `common/` 및 기존 서비스 코드는 변경하지 않는다.

## 현재 동작

- `capture/`: 카메라 초기화, 연속 프레임·센서/단조 시각 기록, FPS·간격·오류·프로세스 자원 측정, 이미지 저장, 종료 시 Camera API 해제. Linux V4L2를 사용하지 않는다.
- `camera.c`: Camera API NV12 프레임을 RGB로 변환하고 180° 회전한 뒤 JPEG 압축 전 640×360에서 처리한다. 현재 보드 입력은 2304×1296이며 GUI 전송은 384×216이다.
- `lane_preview.c/.h`: ROI → 선택적 BEV → HSV 노랑/흰색 추출 → 24개 높이 구간의 독립 sliding windows → 양쪽 경계의 중앙 경로. 색 기준은 OpenCV식 H 범위 0..179에서 노랑 H=18..35, S≥90, V≥90; 흰색 S≤100, V≥180이다.
- 새 경로는 양쪽 선이 충분히 관측된 연속 3프레임에서 확인한 뒤 유효 처리하고 폭·이전 경로를 학습한다. 이미 확인된 최근 경로는 즉시 재획득한다. 이후 한쪽 선만 보이면 마지막 양쪽 관측부터 최대 500ms 동안 추정한다. 양쪽 유실, 오래된 프레임, 경계 충돌, ROI 변경에는 추정을 중단한다. 추정 프레임으로 유효 기간을 연장하지 않는다.
- `dashboard.html`: 원본+ROI / ROI 또는 BEV+중앙 경로의 두 화면을 나란히 표시한다. 원본 좌표의 기본 ROI는 전체 폭과 높이(상단 0%부터 아래 끝까지)다. BEV는 기본 꺼짐이며 사각형 ROI 잘라내기와 원근 보정을 구분한다. BEV용 네 점은 실제 바닥의 대응점을 기준으로 보정해야 한다.
- `auto_guard.h`: 명시적으로 arm한 자동 명령에만 차선 유실·500ms 초과 영상 및 명령 지연 정지를 적용한다. 정지 후 명시적 재arm이 필요하다. GUI 수동 주행에는 적용하지 않는다. 자동 조향/속도 제어기는 연결되어 있지 않다.
- 카메라 슬라이더는 보드의 마지막 적용 명령값을 표시한다. 서보 실제 각도 피드백은 없다. 2026-12-02 확인한 사용자 설정은 상하(tilt)=124°, 좌우(pan)=82°다. 서버 시작 시 서보 각도 명령을 보내지 않는다. 전원 투입 시 서보 보드 자체 동작까지 소프트웨어로 고정했다고 검증한 것은 아니다.

## 전체 프로세스에서의 위치

| 프로세스 | 역할 | 이 작업의 연결 상태 |
|---|---|---|
| camera_service | 영상 수집·프레임 제공 | 실제 수집은 이 검증 도구에서 확인; 서비스 프레임 전달 통합은 남음 |
| sensor_service | 초음파·IR 등 센서 처리 | 대시보드에서 실제 값을 확인; 서비스 통합은 별도 |
| lane_mission | 차선 경계·중앙 경로·오차 및 추종 제어 | 인식 코어와 녹화 재생 검증 구현; 기존 main.c의 IPC/제어에 미연결 |
| obstacle_mission | 장애물 판단·회피 미션 | 이번 범위 아님 |
| decision_service | FSM·미션 우선순위·명령 선택 | 이번 인식 결과에 미연결 |
| control_service | 최종 조향·속도 출력·안전 정지 | 자동 차선 추종 실차 검증 전 |

이 도구는 일곱 번째 자율주행 프로세스가 아니다. 모터·센서·카메라에 직접 접근하므로 다른 하드웨어 제어 서비스와 동시에 실행하지 않는다. 검증용 500ms 정책을 공통 IPC의 서비스 타임아웃으로 간주하지 않는다. 공유 메모리/메시지 스키마는 수정하지 않았다.

## 빌드와 확인

Windows PowerShell, 설치된 QNX SDP 8.0의 AArch64 컴파일러와 Camera API 헤더/라이브러리가 필요하다. 기본 SDP 경로는 `$HOME/qnx800`이며 기존 `QNX_HOST`, `QNX_TARGET`, `QNX_CONFIGURATION`을 우선한다. 다른 설치 위치는 `QNX_SDP_ROOT`로 지정한다.

```powershell
cd lane_mission/preview
./build.ps1
python check_ui.py                 # Node.js의 JavaScript 구문 검사
python validation/compare.py       # 저장된 CSV 정합성 및 검출 수 비교
```

Linux/WSL에서는 `sh test_processing.sh`로 하드웨어 없는 HSV·ROI·추적·안전 정책 단위 검증을 실행한다. QNX 빌드는 추가로 실제 main.c 명령 처리기를 스텁으로 검증하는 `test_auto_integration`을 만든다. QNX에서 다음 다섯 테스트를 실행한다.

```sh
./test_lane_preview
./test_lane_tracking
./test_lane_acquisition
./test_auto_guard
./test_auto_integration
```

실행파일과 HTML을 별도 디렉터리로 전송하고 QNX에서 실행한다. 기존 서버가 같은 카메라/포트를 쓰고 있으면 먼저 정상 종료한다. 종료는 SIGINT 또는 SIGTERM을 사용한다.

```sh
cd /data/home/qnxuser/dashboard-vision
./raspbot_dash -u 3 -p 8080
# 노트북 브라우저: http://192.168.138.2:8080/
# 상태: GET /status
```

서버의 `-n`은 I2C만 끄는 dry-run이며 센서·카메라 및 부저를 포함한 모든 하드웨어 접근을 막는 옵션은 아니다. `-c`는 카메라 끄기다. 자동 정지 경로는 WebSocket `auto_arm` / `auto_move`에서만 사용한다. `move`는 수동 모드로 전환한다. 자동 제어 연결은 추후 제어 담당자와 진행한다. GUI 영상 패킷의 8바이트 헤더에서 경로 플래그는 bit7=valid, bit6=estimated, 하위 6bit=점 개수다. 초록은 직접 관측, 주황은 한쪽 선으로 추정한 경로다.

## 녹화와 재생

`capture_test`는 기존 출력 디렉터리와 1..60초를 받는다. 최소 30초 검증 예:

```sh
mkdir -p /data/home/qnxuser/camera-test
./capture/capture_test 3 30 /data/home/qnxuser/camera-test
```

`capture_lap SECONDS OUTPUT.nv12seq`는 unit 3 영상을 파일 끝에 추가하므로 새 출력 경로를 사용한다. `capture_preview SECONDS OUTPUT.nv12seq`는 마지막 한 프레임을 원자적으로 갱신한다. 두 도구의 시간 범위는 1..3600초이며 SIGINT/SIGTERM으로 일찍 종료할 수 있다. 녹화 형식은 프레임마다 `QNXNV12 width height sensor_us index\n` 다음에 stride를 제거한 NV12 데이터가 이어지는 자체 형식이다. 원본 녹화는 카메라 설치 방향 그대로이며 재생기는 RGB 변환 후 180° 회전한다. 재생은 카메라·모터를 열지 않는다.

```sh
./replay_recording INPUT.nv12seq result.csv /existing/output/sample validation/roi.txt
./export_recording_preview INPUT.nv12seq preview.mjpg
```

exporter의 결과는 512×288 연속 JPEG다. 노트북 FFmpeg로 실제 기록 시각에 따른 FPS를 지정해 MP4로 변환할 수 있다. 아래 경로는 초기 검증 녹화의 보관 위치다. NV12SEQ 원본은 Git에 넣지 않는다. 이후 사용자가 요청한 각도별 보기용 MP4 세 개는 별도로 [2026-12-02 녹화 모음](validation/recordings/20261202/README.md)에 보관한다.

- QNX 원본: `/data/home/qnxuser/camera_validation_20261127/manual_track_20261201_185845.nv12seq`
- 노트북 보기용: `C:/Users/ss/qnx_project/diagnostics/capture-validation-20261127/manual-recordings/20261201_185845/manual-track-preview.mp4`

## 녹화본 검증 결과와 제약

2026-12-01 수동 주행 녹화는 124.955초, 1866프레임이며 정상 종료 때 수집 오류는 0건이었다. 전 구간이 정상적인 트랙 주행은 아니며 이동·가림·트랙 이탈 장면이 포함되어 있다.

동일 프레임/시각과 전체 폭 ROI로 비교한 결과, 이전 방식 valid=825 → sliding windows 및 제한된 한쪽 선 추정 valid=929(양쪽 직접 관측 909, 추정 20)였다. 새로 valid가 된 123프레임, 이전 valid가 사라진 19프레임이다. 재생 당시 평균 처리시간 21.516ms, 관측된 추정 최대 이력 나이는 399.9ms였다. 이는 **검출기의 출력 개수이며 정확도가 아니다**. `validation/`에 전후 CSV, 비교 그림, 설정과 요약을 보관한다.

19프레임을 압축 보기용 영상으로 수동 확인한 결과, 벽/바닥 등 이전 오검출 장면과 실제 차선이 보이는데 놓친 장면이 모두 있었다. `regression-review.csv`는 정성 검토 메모이며 정답 라벨이 아니다. 횡단보도, 급회전, 한쪽 경계와 차선 밖 물체의 구분은 추가 검증이 필요하다. 안정적인 트랙 구간을 별도로 라벨링하고 현재 고정 카메라 각도에서 BEV를 보정한 뒤 `lane_mission` IPC 연결·오차 계산·추종 제어 및 자동 정지 실차 시험을 진행해야 한다.

실시간 GUI에는 Wi-Fi 상태에 따라 지연이 발생할 수 있다. 카메라 FPS와 화면 수신 FPS를 구분한다. 오늘의 CPU/메모리 안정성 수치는 새로 측정하지 않았으며 추정값을 기재하지 않는다. 부팅 시 무회전 유지도 전원 재인가 시험 전에는 보장하지 않는다.

2026-12-02 검증: QNX AArch64 전체 빌드 성공, WSL 처리/추적/초기확인/보호 테스트 4개 성공, 실제 QNX 보드에서 처리/추적/초기확인/보호/명령 통합 테스트 5개 성공(명령 통합은 하드웨어 스텁). HTML JavaScript 구문 검사 및 전후 CSV 1866개 프레임 정합성 비교도 통과했다. GUI 각도 표시 동기화는 배포하고 상하 124°/좌우 82°와 트랙 영상으로 확인했다. 바깥 트랙 보정 코드는 파일 재생으로 검증했으며 실시간 서버는 이전 바이너리를 유지했다.

축 표기 정정(2026-12-02): 사용자가 실제 장착 축을 확인한 결과 서보 ID 1은 상하(tilt), ID 2는 좌우(pan)다. 기존 서버 JSON의 `servo.pan`/`servo.tilt`와 HTML 내부 ID는 각각 ID 1/2를 가리키는 기존 호환 이름으로 남겼다. GUI에는 물리 축 이름을 올바르게 표시하며 상태값의 순서는 상하/좌우다. 축 이름 정정은 서보 명령이나 각도 변경을 발생시키지 않는다. 녹화 파일의 기존 `pan130_tilt82` 이름도 호환을 위해 유지하지만 실제 값은 상하 130°/좌우 82°다.

바깥 트랙 상하 130°/좌우 82° 보정 결과와 재현 자료: [2026-12-02 곡선 보정](validation/outer-curve-20261202/README.md).
