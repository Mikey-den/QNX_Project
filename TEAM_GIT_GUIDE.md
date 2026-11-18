# 팀 Git 사용 가이드

저장소: https://github.com/hs-lim67/QNX_project (private)

명령어는 모두 **PowerShell**에서, **저장소 폴더 안에서** 실행합니다.

---

## 1. 처음 한 번만 (팀원)

1. 메일로 온 GitHub 초대(**hs-lim67/QNX_project**)를 **Accept** 합니다.
2. Git이 없으면 설치합니다: https://git-scm.com/download/win (옵션은 기본값 그대로).
3. 내 이름/메일을 등록합니다. 메일은 **GitHub 계정 메일**과 같게 넣어야 커밋이 내 계정에 연결됩니다.
   ```
   git config --global user.name "내이름"
   git config --global user.email "github계정메일@example.com"
   ```
4. **다른 프로젝트 폴더 바깥**(예: `C:\`)에서 저장소를 받습니다.
   ```
   cd C:\
   git clone https://github.com/hs-lim67/QNX_project.git
   ```
   → `C:\QNX_project` 폴더가 생깁니다.
   ⚠️ 이미 git 저장소인 폴더 안에서 `git clone` 하면 안 됩니다 (저장소 안에 저장소가 생김).
5. Momentics 실행 → 워크스페이스로 `C:\QNX_project` 선택 →
   **File → Import → General → Existing Projects into Workspace** → `C:\QNX_project` 선택 →
   `team10_final_2026` 체크 → Finish.
6. 처음 `git push` 할 때 로그인 창이 뜨면 **Sign in with your browser** 를 선택합니다.
   (아이디/비밀번호 직접 입력은 GitHub가 막아서 실패합니다.)

---

## 2. 매일 작업 순서

```
git pull                         # ① 작업 시작 전: 남이 올린 것 받기
# ... Momentics에서 코드 수정, 빌드, 테스트 ...
git status                       # ② 뭐가 바뀌었는지 확인
git add -A                       # ③ 바뀐 파일 전부 담기
git commit -m "모터 PWM 제어 추가"  # ④ 무엇을 했는지 한 줄로 저장
git push                         # ⑤ GitHub에 올리기
```

- 커밋 메시지는 **실제로 한 일**을 적습니다.
- 빌드가 안 되는 코드는 가능하면 push하지 않습니다 (다른 사람 빌드가 깨짐).
- 자주 pull / push 할수록 충돌이 줄어듭니다.

---

## 3. 자주 생기는 상황

| 상황 | 해결 |
|---|---|
| push 했더니 `rejected` / `fetch first` | 다른 사람이 먼저 올린 것. `git pull` 후 다시 `git push` |
| pull 했더니 `CONFLICT` | 같은 줄을 둘이 고친 것. 해당 파일에서 `<<<<<<<` ~ `>>>>>>>` 부분을 보고 남길 코드만 남긴 뒤 `git add -A` → `git commit` → `git push` |
| pull 하려는데 `Your local changes would be overwritten` | 내 수정을 먼저 커밋(`git add -A` → `git commit -m "..."`) 하고 다시 `git pull` |
| 실수로 고친 파일을 원래대로 | `git restore 파일경로` (⚠️ 그 파일의 수정 내용이 사라짐) |
| `Password authentication is not supported` | 로그인 창에서 브라우저 로그인 선택 |

---

## 4. 충돌 줄이는 규칙

- **역할별로 파일을 나눕니다.** 예: `motor.cpp`, `camera.cpp`, `sensor.cpp`, `main` 은 담당자 1명.
  한 파일을 여러 명이 동시에 고치지 않으면 충돌이 거의 안 납니다.
- 공통 파일(`Makefile`, `common.mk`, `.cproject`)을 고칠 때는 단톡에 먼저 말합니다.
- 빌드 결과물(`*.o`, 실행 파일), Momentics `.metadata` 는 자동으로 제외됩니다 (`.gitignore`). 억지로 올리지 않습니다.

---

## 5. 폴더 구조

```
QNX_project/
├─ team10_final_2026/      # Momentics 프로젝트 (소스, Makefile)
├─ hardware_reference/     # 하드웨어 사진
├─ RPI_SETUP_NOTES.md      # 라즈베리파이 접속/설정 메모
└─ TEAM_GIT_GUIDE.md       # 이 문서
```
