$ErrorActionPreference = 'Stop'
$sdkRoot = if ($env:QNX_SDP_ROOT) { $env:QNX_SDP_ROOT } else { Join-Path $env:USERPROFILE 'qnx800' }
if (-not $env:QNX_HOST) { $env:QNX_HOST = Join-Path $sdkRoot 'host/win64/x86_64' }
if (-not $env:QNX_TARGET) { $env:QNX_TARGET = Join-Path $sdkRoot 'target/qnx' }
if (-not $env:QNX_CONFIGURATION) { $env:QNX_CONFIGURATION = Join-Path $env:USERPROFILE '.qnx' }
if (-not (Test-Path "$env:QNX_HOST/usr/bin/qcc.exe")) { throw 'Set QNX_SDP_ROOT or QNX_HOST/QNX_TARGET to an installed QNX SDP 8.0 SDK.' }
Push-Location $PSScriptRoot
try {
    foreach ($captureName in @('capture_test','capture_lap','capture_preview')) {
        & "$env:QNX_HOST/usr/bin/qcc.exe" -Vgcc_ntoaarch64le -std=gnu11 -D_QNX_SOURCE -Wall -Wextra -Werror -O2 -g -o "capture/$captureName" capture/camera_capture.c "capture/$captureName.c" -lcamapi -lm
        if ($LASTEXITCODE -ne 0) { throw "Capture build failed: $captureName" }
    }
    & "$env:QNX_HOST/usr/bin/qcc.exe" -Vgcc_ntoaarch64le -std=gnu11 -D_QNX_SOURCE -Wall -Wextra -Werror -O2 -o export_recording_preview export_recording_preview.c
    if ($LASTEXITCODE -ne 0) { throw 'Video preview exporter build failed' }
    & "$env:QNX_HOST/usr/bin/qcc.exe" -Vgcc_ntoaarch64le -std=gnu11 -D_QNX_SOURCE -Wall -Wextra -Werror -O2 -g -o test_lane_acquisition test_lane_acquisition.c lane_preview.c -lm
    if ($LASTEXITCODE -ne 0) { throw 'Acquisition tests build failed' }
    & "$env:QNX_HOST/usr/bin/qcc.exe" -Vgcc_ntoaarch64le -std=gnu11 -D_QNX_SOURCE -Wall -Wextra -Werror -O2 -g -o test_lane_tracking test_lane_tracking.c lane_preview.c -lm
    if ($LASTEXITCODE -ne 0) { throw 'Tracking tests build failed' }
    & "$env:QNX_HOST/usr/bin/qcc.exe" -Vgcc_ntoaarch64le -std=gnu11 -D_QNX_SOURCE -Wall -Wextra -Werror -O2 -g -o test_auto_integration test_auto_integration.c -lm
    if ($LASTEXITCODE -ne 0) { throw 'Integration test build failed' }
    & "$env:QNX_HOST/usr/bin/qcc.exe" -Vgcc_ntoaarch64le -std=gnu11 -D_QNX_SOURCE -Wall -Wextra -Werror -O2 -g -o replay_recording replay_recording.c lane_preview.c -lm
    if ($LASTEXITCODE -ne 0) { throw 'Recording replay build failed' }
    & "$env:QNX_HOST/usr/bin/qcc.exe" -Vgcc_ntoaarch64le -std=gnu11 -D_QNX_SOURCE -Wall -Wextra -Werror -O2 -g -o test_auto_guard test_auto_guard.c
    if ($LASTEXITCODE -ne 0) { throw 'Auto guard test build failed' }
    & "$env:QNX_HOST/usr/bin/qcc.exe" -Vgcc_ntoaarch64le -std=gnu11 -D_QNX_SOURCE -Wall -Wextra -Werror -O2 -g -o test_lane_preview test_lane_preview.c lane_preview.c -lm
    if ($LASTEXITCODE -ne 0) { throw 'Test build failed' }
    & "$env:QNX_HOST/usr/bin/qcc.exe" -Vgcc_ntoaarch64le -std=gnu11 -D_QNX_SOURCE -Wall -Wextra -Werror -O2 -g -o replay_lane replay_lane.c lane_preview.c -lm
    if ($LASTEXITCODE -ne 0) { throw 'Replay build failed' }
    & "$env:QNX_HOST/usr/bin/qcc.exe" -Vgcc_ntoaarch64le -std=gnu11 -D_QNX_SOURCE -Wall -Wextra -Werror -O2 -g -o raspbot_dash main.c motor.c sensors.c camera.c web.c lane_preview.c -lsocket -lcamapi -lm
    if ($LASTEXITCODE -ne 0) { throw 'Dashboard build failed' }
} finally { Pop-Location }
