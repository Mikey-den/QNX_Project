#!/bin/sh
# 트랙 주행: 자율주행 프로세스 6개를 한 번에 켠다 (파이에서 실행).
#   cd ~/rb && ./run_track.sh            <- 켜기 (차는 아직 안 움직임, IDLE)
#   ./rbctl_g start                       <- 출발
#   ./rbctl_g stop                        <- 정지 (IDLE)
#   ./stop_track.sh                       <- 전부 끄기
#
# 설정은 실행할 때 앞에 붙여서 바꾼다. 예)  SPEED=60 LINES=3 ./run_track.sh
#   SPEED   기본 속도 0~255                  (기본 65, 12-07 run11: 50 은 코너에서 오히려 실패, run28: 코너에서 거의 멈춰 70 으로)
#   KP KH KD KS  조향 계수                   (기본 1.0 0.8 0.05 0.4, KS = 조향만큼 감속)  ← 12-07 run08: 0.3 은 코너에서 늦어 바깥선까지 감
#   KI      중앙 복귀(직선에서 한쪽으로 치우치면 서서히 중앙으로) (기본 0.3, 0=끔)
#   LOOKE   중앙 오차를 재는 화면 높이 0~1 (기본 0.65, 작을수록 멀리 봄 = 코너를 일찍 돎)
#   LOOKF   코너 예측(head) 먼 쪽 높이   (기본 0.40, 작을수록 멀리 봄)
#   HDZ     코너 무시폭                  (기본 0.25, 클수록 코너를 늦게 꺾기 시작. 0.05 단위로 조절)
#   CDELAY  코너 진입 지연 ms            (기본 150, 코너가 보인 뒤 이만큼 직진하다 꺾음. 50 단위로 조절)
#   CSPEED  코너 속도 상한               (기본 85, 코너가 보이면 SPEED 대신 이 속도 기준. SPEED 이상이면 끔, 12-11 run95)
#   ** CDELAY KS LOOKF SMAX CSPEED 는 ~/rb/lane.conf (대시보드 '코너 주행 설정' 카드에서 저장) 값이 기본값보다 우선. 켤 때 적용 **
#   SMAX    최대 조향 0~1                (기본 0.5, 12-11 run51: 0.55 는 코너를 좁게 돌아 꼭짓점에서 노란선을 밟음. 1 이면 안쪽 바퀴가 멈춰 제자리 회전. 클수록 급하게 꺾음. 차선에서 많이 벗어나면 1.0 까지 자동으로 풂)
#   OFFSET  카메라 중앙 보정 -1~1        (기본 camera.conf 값 또는 0. +면 경로를 왼쪽으로 = 차가 왼쪽으로)
#   TILT PAN  카메라 서보 각도             (기본 camera.conf 값 또는 130 82. 대시보드에서 맞추고 '저장')
#   REC     주행 영상 저장 초당 장수, 0=안 함 (기본 10, logs/runNN/frames/*.jpg)
#   LINES   도착으로 볼 정지선 수, 0=멈추지 않고 계속 주행 (기본 0: 대회에서 정지선 정지 불필요)
#   MINRUN  최소 주행 시간(초)               (기본 20)
#   OBS     1=장애물 판단 켬, 0=끔(차선만 시험) (기본 1)
#   STOPCM RELCM  장애물 정지/해제 거리(cm)   (기본: 회피 켜면 12 20 = 마지막 안전장치, 회피 끄면 25 35)
#   AVOID   장애물 회피 켬/끔: 0=회피 끔(장애물 앞 정지만), 그 밖 = 켬 (기본 30, 12-11)
#           ** 단계별 각도·시간·시작 거리·속도는 ~/rb/avoid.conf (대시보드 '장애물 회피 설정' 에서 저장,
#              decision 이 1초마다 보고 바로 적용). 파일이 없으면 아래 AV* 값으로 새로 만듦 **
#           시간 동작: 왼쪽 AVANGLE 도 AVTURN ms -> 오른쪽 같은 만큼(나란히) -> 직진 AVSTRAIGHT ms
#                      -> 오른쪽 AVANGLE 도 AVTURN ms -> 왼쪽 같은 만큼(나란히, 원래 차로) -> 차선 추종
#   AVSPEED 회피 동작 속도                   (기본 70. 조향 = 각도/(1.5*속도*꺾는시간), 1.0 넘으면 막힘)
#   AVANGLE 한 번 꺾는 각도(도)              (기본 55. 돌아올 땐 나간 것과 같은 조향·시간으로 되돌림. 자이로가 없어 속도*조향*시간으로 계산. 탑뷰로 보고 덜 꺾이면 키움)
#   AVTURN  한 번 꺾는 시간 ms               (기본 1000. run66 뒤 0.5초 -> 1초)
#   AVSTRAIGHT 비켜 난 채 직진 시간 ms       (기본 0 = 직진 없이 왼쪽 -> 오른쪽 -> 왼쪽 S 자 복귀, 12-11 시험. run71: 3초는 너무 김)
#   MINPWM  모터 최소 출력(데드존 보정)       (기본 0)
#   TRIM    좌우 쏠림 보정 "L,R"             (기본 1.0,0.9, 12-11: 직선에서 늘 오른쪽 조향 +0.1 이 필요할 만큼 왼쪽으로 쏠려 오른쪽 바퀴 0.9배)
#   FLOOR   트랙 바닥 최대 밝기              (기본 150)
#   LANE    outer | inner                  (기본 outer)

cd "$(dirname "$0")" || exit 1

# 카메라 각도·중앙 보정 고정값 (대시보드 '카메라 각도 저장' 버튼이 만드는 파일: TILT= PAN= OFFSET=)
CAM_TILT=130; CAM_PAN=82; CAM_OFFSET=0
if [ -f camera.conf ]; then
    # 숫자가 아니면 무시 (12-07 버그: 잘못 읽어 control_service 가 기본 각도로 돌아갔음)
    T=$(sed -n 's/^TILT=//p' camera.conf | head -1);   case "$T" in ''|*[!0-9]*) ;; *) CAM_TILT=$T ;; esac
    P=$(sed -n 's/^PAN=//p' camera.conf | head -1);    case "$P" in ''|*[!0-9]*) ;; *) CAM_PAN=$P ;; esac
    O=$(sed -n 's/^OFFSET=//p' camera.conf | head -1); case "$O" in ''|*[!-+0-9.]*) ;; *) CAM_OFFSET=$O ;; esac
fi
TILT=${TILT:-$CAM_TILT}; PAN=${PAN:-$CAM_PAN}; OFFSET=${OFFSET:-$CAM_OFFSET}

# 코너 값 (대시보드 '코너 주행 설정' 이 만드는 파일: CDELAY= KS= LOOKF= SMAX=, 12-11). 명령줄에 준 값이 우선
if [ -f lane.conf ]; then
    for K in CDELAY KS LOOKF SMAX CSPEED; do
        V=$(sed -n "s/^$K=//p" lane.conf | head -1)
        case "$V" in ''|*[!0-9.]*) continue ;; esac       # 숫자만
        eval "[ -z \"\$$K\" ] && $K=$V"
    done
fi

SPEED=${SPEED:-65}; KP=${KP:-1.0}; KH=${KH:-0.8}; KD=${KD:-0.05}; KS=${KS:-0.4}
KI=${KI:-0.3}; LOOKE=${LOOKE:-0.65}; LOOKF=${LOOKF:-0.40}; HDZ=${HDZ:-0.25}; CDELAY=${CDELAY:-150}; SMAX=${SMAX:-0.5}; CSPEED=${CSPEED:-85}; REC=${REC:-10}
LINES=${LINES:-0}; MINRUN=${MINRUN:-20}; OBS=${OBS:-1}
AVOID=${AVOID:-30}; AVSPEED=${AVSPEED:-70}; AVANGLE=${AVANGLE:-55}; AVTURN=${AVTURN:-1000}; AVSTRAIGHT=${AVSTRAIGHT:-0}
# 회피를 켜면 정지 거리는 회피 시작(AVOID)보다 훨씬 짧게: 25 면 피하려고 다가가는 중에 멈춰 버림
if [ "$AVOID" != "0" ]; then STOPCM=${STOPCM:-12}; RELCM=${RELCM:-20}; else STOPCM=${STOPCM:-25}; RELCM=${RELCM:-35}; fi
MINPWM=${MINPWM:-0}; TRIM=${TRIM:-1.0,0.9}; FLOOR=${FLOOR:-150}; LANE=${LANE:-outer}

# 수동 조작 대시보드(내 것 / A 의 dashboard-vision)와 동시에 돌리면 모터·GPIO 가 충돌함.
# 모니터 모드 대시보드(raspbot_dash -M)는 하드웨어를 안 쓰므로 함께 실행해도 됨.
if pidin -F "%N %A" | awk '$1 == "raspbot_dash" && !/ -M/ { found = 1 } END { exit !found }'; then
    echo "!! 수동 조작 대시보드(raspbot_dash)가 실행 중입니다. 먼저 끄세요:  slay -f raspbot_dash"
    echo "   (모니터 모드로 켜면 같이 쓸 수 있음:  cd ~/dashboard && ./raspbot_dash -M)"
    exit 1
fi
if pidin -F "%N" | grep -q "_service_g\|_mission_g"; then
    echo "!! 이미 실행 중입니다. 먼저 ./stop_track.sh"
    exit 1
fi

# 파이에 시계 배터리가 없어 날짜가 맞지 않으므로 순서 번호로 폴더를 만든다 (run01, run02, ...)
mkdir -p logs
N=$(ls -d logs/run* 2>/dev/null | wc -l)
RUN=run$(printf %02d $((N + 1)))
LOG=logs/$RUN
mkdir -p "$LOG"
SET="SPEED=$SPEED KP=$KP KH=$KH KI=$KI KD=$KD KS=$KS LOOKE=$LOOKE LOOKF=$LOOKF HDZ=$HDZ CDELAY=$CDELAY SMAX=$SMAX CSPEED=$CSPEED OFFSET=$OFFSET TILT=$TILT PAN=$PAN LINES=$LINES MINRUN=$MINRUN OBS=$OBS STOPCM=$STOPCM RELCM=$RELCM MINPWM=$MINPWM TRIM=$TRIM FLOOR=$FLOOR LANE=$LANE REC=$REC AVOID=$AVOID AVSPEED=$AVSPEED AVANGLE=$AVANGLE AVTURN=$AVTURN AVSTRAIGHT=$AVSTRAIGHT"
echo "== 설정: $SET"
echo "== 기록 폴더: ~/rb/$LOG"
echo "$SET" > "$LOG/settings.txt"
rm -f logs/latest; ln -s "$RUN" logs/latest 2>/dev/null

DEC_OPT="-L $LINES -T $MINRUN"
[ "$OBS" = "0" ] && DEC_OPT="$DEC_OPT -O"
if [ "$AVOID" != "0" ]; then
    DEC_OPT="$DEC_OPT -V $AVOID -W $AVSPEED -Y $AVANGLE -Z $AVTURN -X $AVSTRAIGHT -P $PWD/avoid.conf"
    if [ ! -f avoid.conf ]; then     # 처음 한 번: 기본값으로 만듦 (이후엔 대시보드에서 바꿈)
        printf '# 장애물 회피 설정 (대시보드에서 저장). decision 이 1초마다 보고 바로 적용\n' > avoid.conf
        printf 'DIST=%s\nSPEED=%s\nA1=%s\nT1=%s\nA2=%s\nT2=%s\nS=%s\nA3=%s\nT3=%s\nA4=%s\nT4=%s\n' \
            "$AVOID" "$AVSPEED" "$AVANGLE" "$AVTURN" "$AVANGLE" "$AVTURN" "$AVSTRAIGHT" "$AVANGLE" "$AVTURN" "$AVANGLE" "$AVTURN" >> avoid.conf
        echo "RK=100" >> avoid.conf      # 오른쪽 꺾기 세기 % (12-12 run111)
    fi
    cp avoid.conf "$LOG/avoid.conf.start"   # 켤 때 값 (주행 중 바꾼 값은 decision.log 에 한 줄씩 남음)
fi

./control_service_g -m "$MINPWM" -t "$TRIM" -c "$TILT,$PAN" > "$LOG/control.log" 2>&1 &
./sensor_service_g  > "$LOG/sensor.log" 2>&1 &
./camera_service_g  > "$LOG/camera.log" 2>&1 &
./decision_service_g $DEC_OPT > "$LOG/decision.log" 2>&1 &
sleep 2
if [ "$OBS" != "0" ]; then
    ./obstacle_mission_g -s "$STOPCM" -r "$RELCM" > "$LOG/obstacle.log" 2>&1 &
fi
REC_OPT=""
[ "$REC" != "0" ] && REC_OPT="-r $LOG/frames -R $REC"
./lane_mission_g -s "$SPEED" -p "$KP" -k "$KH" -i "$KI" -d "$KD" -g "$KS" -e "$LOOKE" -a "$LOOKF" -z "$HDZ" -c "$CDELAY" -x "$SMAX" -C "$CSPEED" -o "$OFFSET"     -F "$FLOOR" -T "$LANE" -l "$LOG/lane.csv" $REC_OPT > "$LOG/lane.log" 2>&1 &
sleep 2

echo "== 상태 (IDLE 이면 정상. 차는 아직 안 움직임)"
./rbctl_g status
./rbctl_g sensor
echo ""
echo "준비 끝. 차를 출발 정지선에 놓고:   ./rbctl_g start     (멈추기: ./rbctl_g stop)"
echo "상태 계속 보기: ./rbctl_g watch   /   전부 끄기: ./stop_track.sh"
