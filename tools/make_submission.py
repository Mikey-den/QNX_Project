"""제출용 zip 만들기: team10_final_2026.zip (Momentics 워크스페이스, 압축을 풀면 바로 Import·빌드)

    python tools/make_submission.py [출력.zip]      (기본 출력 = 저장소 맨 위 team10_final_2026.zip, git 에는 안 올라감)

- git 이 관리하는 파일만 넣음 (아직 커밋 안 한 새 파일도 .gitignore 에 안 걸리면 포함).
  빌드 결과물(*_g, *.o), Momentics .metadata, 주행 기록(replay_results/)은 자동으로 빠짐.
- 큰 녹화 영상(팀원 A 시제품의 validation/recordings, 약 37MB)은 뺌.
- 압축 안 맨 위 폴더 이름 = team10_final_2026 (워크스페이스 폴더).
"""
import os
import subprocess
import sys
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOP = "team10_final_2026"
EXCLUDE_PREFIX = (
    "tools/lane_preview_prototype/validation/recordings/",
)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, TOP + ".zip")
    files = subprocess.run(["git", "ls-files", "-c", "-o", "--exclude-standard", "-z"], cwd=ROOT,
                           capture_output=True, check=True).stdout.decode("utf-8").split("\0")
    files = sorted(f for f in files if f and os.path.isfile(os.path.join(ROOT, f))
                   and not f.startswith(EXCLUDE_PREFIX))
    total = 0
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for f in files:
            z.write(os.path.join(ROOT, f), TOP + "/" + f)
            total += os.path.getsize(os.path.join(ROOT, f))
    print(f"{out}: 파일 {len(files)}개, 원본 {total / 1e6:.1f}MB -> zip {os.path.getsize(out) / 1e6:.1f}MB")
    projects = sorted(os.path.dirname(f) for f in files if f.endswith("/.project") or f == ".project")
    print("Momentics 프로젝트:", ", ".join(projects))


if __name__ == "__main__":
    main()
