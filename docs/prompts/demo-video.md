# 프롬프트: 시연 영상 만들기 (탑뷰 + 1인칭 + 상태 표시)

> 사용법: QNX_Project 폴더에서 Claude Code를 열고, 아래 "프롬프트" 블록을 그대로 붙여 넣는다.
> `<...>`는 그때 상황에 맞게 바꾼다.

## 프롬프트

```
QNX_Project 포트폴리오용 시연 영상을 만들고 싶어. 먼저 AGENTS.md, docs/TRACK_RUN.md §6, tools/replay/README.md를 읽고 시작해.

## 목표
채용 담당자가 10초 안에 "실제로 돌아가는 시스템"이라는 걸 알 수 있는 영상을 만든다.
1. 합성 영상(mp4): 한 화면에 나란히
   - 왼쪽: 휴대폰 탑뷰 영상
   - 오른쪽: 차 카메라 1인칭 + 인식 결과 오버레이 (tools/replay/overlay_video.py가 그리는 것: 노란선·흰선, 목표 경로, 조향 화살표, 모드)
   - 아래: 상태 표시줄 = 시간, decision 상태(RUN / AVOID_OUT / AVOID_PASS / AVOID_BACK / STOP_*), 속도, 조향, 초음파 거리, 바퀴 수
2. README 맨 위에 넣을 GIF: 장애물 회피 한 번이 들어간 10초 안쪽, 5MB 이하, 가로 720px 안팎
3. 유튜브(일부 공개)에 올릴 전체 영상(mp4). 이건 git에 넣지 않는다.

## 재료 (주행 <runNN>)
- 파이 ~/rb/logs/<runNN>/
  - frames/*.jpg: 차 카메라, 초당 10장, 파일 이름 = lane.csv의 frame 번호 (run_track.sh 기본 REC=10)
  - lane.csv: frame, t_ms, mode, steer, speed, ... (열 목록은 AGENTS.md §8)
  - decision.log: 상태 변화, settings.txt: 그때 설정
- PC로 가져오기: scp -o MACs=hmac-sha2-512 -r qnxuser@<파이주소>:rb/logs/<runNN> logs/
  (파이 주소는 그때 핫스팟·랜선에 따라 다름. TRACK_RUN.md §1 참고. Windows 기본 ssh 말고 Git Bash ssh)
- 탑뷰: 휴대폰 영상 <파일 경로>
- 처음 시도할 대상: run117 (v2 최종 검증 주행, 7바퀴·회피 7번). 파이에 logs/run117이 남아 있는지부터 확인. 없으면 남아 있는 가장 최근 v2 주행으로 하고, 영상 설명에 실제 run 번호를 쓴다.

## 시간 맞추기
- lane.csv의 t_ms는 프로그램 시작 기준이고, 탑뷰 영상 시각과 다르다.
- "차가 처음 움직이는 순간"과 "코너에서 조향이 커지는 순간"을 양쪽에서 찾아 오프셋을 구하고, 두 지점에서 오차가 0.2초 안인지 확인한다.
- decision.log의 상태 변화 시각도 같은 기준으로 맞춘다 (형식은 직접 열어 보고 파악).

## 만드는 방식
- 기존 도구를 먼저 재사용한다: tools/replay/overlay_video.py, tools/analysis/video_sheet.py. 고칠 필요가 있으면 새 스크립트 tools/demo/make_demo.py로 만들고 기존 파일은 바꾸지 않는다.
- Python + OpenCV(cv2). GIF는 ffmpeg가 있으면 palettegen으로, 없으면 Pillow로.
- 탑뷰는 30fps, 1인칭은 10fps라서 합성 영상은 탑뷰 기준 30fps로 하고 1인칭은 가장 가까운 프레임을 쓴다.
- 사용법을 tools/demo/README.md에 짧게 남긴다 (명령 한 줄로 다시 만들 수 있게).

## 지킬 것
- mp4, GIF 원본, logs/는 git에 넣지 않는다 (.gitignore 확인). README용 GIF 하나만 docs/media/에 넣고, 5MB를 넘으면 멈추고 알려 줘.
- 커밋·푸시는 내가 요청할 때만. AI가 만든 파일은 커밋 메시지에 "AI-assisted: Claude Code (...)" 표시.
- Wi-Fi 비밀번호, 파이 주소 같은 건 커밋하지 않는다.
- 영상 설명은 정직하게: 실제 run 번호, 날짜, 속도, 편집(배속·자르기) 여부를 적는다.

## 끝나면
1. 결과 파일 경로와 길이·용량을 표로 보여 줘.
2. 합성 영상에서 회피 장면 한 프레임을 캡처해서 보여 줘 (시간이 맞는지 내가 눈으로 확인).
3. README 맨 위 "시연 영상 TODO" 주석 자리에 넣을 마크다운을 제안해 줘 (GIF + 유튜브 링크 자리). 바로 고치지는 말고 먼저 보여 줘.
```

## 다음 주행 때 미리 챙길 것

- [ ] 휴대폰을 거치대에 고정해 트랙 전체가 보이게 위에서 찍기 (손으로 들지 않기)
- [ ] 탑뷰 녹화를 `rbctl start`(또는 대시보드 출발) **전에** 시작하기
- [ ] 대시보드 화면도 남기고 싶으면 Windows `Win + Alt + R`로 브라우저 창 녹화
- [ ] 주행이 끝나면 run 번호를 메모하고, 파이 `logs/runNN`을 바로 PC로 복사해 두기
