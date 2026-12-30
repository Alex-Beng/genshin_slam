param(
    [switch]$Window,
    [switch]$NoWindow
)

$ErrorActionPreference = 'Stop'
if ($NoWindow) { $Window = $false }

. (Join-Path $PSScriptRoot 'env.ps1')

$root = Split-Path -Parent $PSScriptRoot
$build = Join-Path $root 'build'

function Invoke-SlamTest {
    param(
        [string]$Name,
        [string]$Exe,
        [string[]]$Arguments = @(),
        [string]$WorkingDirectory = ''
    )
    Write-Host "`n=== $Name ==="
    if ($WorkingDirectory) { Push-Location $WorkingDirectory }
    try {
        & $Exe @Arguments
        if ($LASTEXITCODE -ne 0) {
            Write-Host "$Name FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
            exit $LASTEXITCODE
        }
    } finally {
        if ($WorkingDirectory) { Pop-Location }
    }
}

Invoke-SlamTest 'EKF mock test' (Join-Path $build 'mock_test.exe')
Invoke-SlamTest 'Graph SLAM test' (Join-Path $build 'graph_test.exe')
Invoke-SlamTest 'Delayed EKF test' (Join-Path $build 'delayed_ekf_test.exe')
Invoke-SlamTest 'Minimap mapping test' (Join-Path $build 'mapping_test.exe')
Invoke-SlamTest 'Result protocol/socket test' (Join-Path $build 'result_test.exe')
Invoke-SlamTest 'Viewer smoke test' (Join-Path $build 'viewer_smoke_test.exe') `
    @('--render', (Join-Path $build 'viewer_smoke.png'))
Invoke-SlamTest 'Simulator core test' (Join-Path $build 'simulator_test.exe') @() $root

Write-Host "`n=== Simulator CLI validation ==="
$simulatorExe = Join-Path $build 'simulator_main.exe'
$previousErrorAction = $ErrorActionPreference
$ErrorActionPreference = 'Continue'
try {
    $null = & $simulatorExe --scenario straight --minimap-mode sideways 2>&1
    if ($LASTEXITCODE -ne 2) {
        Write-Host "simulator_main accepted invalid --minimap-mode (exit $LASTEXITCODE)" -ForegroundColor Red
        exit 1
    }
    $null = & $simulatorExe --scenario straight --noise extreme 2>&1
    if ($LASTEXITCODE -ne 2) {
        Write-Host "simulator_main accepted invalid --noise (exit $LASTEXITCODE)" -ForegroundColor Red
        exit 1
    }
    $null = & $simulatorExe --scenario straight --publish-linger-ms 600001 2>&1
    if ($LASTEXITCODE -ne 2) {
        Write-Host "simulator_main accepted out-of-range --publish-linger-ms (exit $LASTEXITCODE)" -ForegroundColor Red
        exit 1
    }
} finally {
    $ErrorActionPreference = $previousErrorAction
}
Write-Host "[PASS] invalid CLI arguments rejected with exit code 2"

if ($Window) {
    & (Join-Path $PSScriptRoot 'viewer_smoke.ps1')
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

Write-Host "`n=== Simulator end-to-end smoke test ==="
$simDir = Join-Path $build 'sim_smoke'
$simEstDir = Join-Path $build 'sim_smoke_est'
$simVideo = Join-Path $simDir 'video\minimap.avi'
$simEstimate = Join-Path $simEstDir 'trajectory.jsonl'
& (Join-Path $build 'simulator_main.exe') --scenario straight --frames 40 --fps 15 --output-dir $simDir
if ($LASTEXITCODE -ne 0) {
    Write-Host "simulator_main smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}
if (-not (Test-Path -LiteralPath $simVideo)) {
    Write-Host "simulator smoke test missing video: $simVideo" -ForegroundColor Red
    exit 1
}
& (Join-Path $build 'video_slam.exe') --video $simVideo --output-dir $simEstDir
if ($LASTEXITCODE -ne 0) {
    Write-Host "video_slam simulator smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}
$simConfig = Get-Content -Raw -Encoding UTF8 (Join-Path $simDir 'config.json') |
    ConvertFrom-Json
$simVo = Join-Path $simEstDir 'vo_trajectory.jsonl'
& (Join-Path $build 'vo_test.exe') (Join-Path $simDir 'video\scene.avi') `
    --fx $simConfig.camera.fx --fy $simConfig.camera.fy `
    --cx $simConfig.camera.cx --cy $simConfig.camera.cy `
    --max-frames 40 --output $simVo
if ($LASTEXITCODE -ne 0) {
    Write-Host "vo_test simulator smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}
& (Join-Path $build 'simulator_compare.exe') --truth $simDir --estimate $simEstimate `
    --vo $simVo --max-minimap-rmse-px 1.0 --max-loop-error-px 2.0 `
    --max-vo-ate 0.5 `
    --output (Join-Path $build 'sim_smoke_compare.json')
if ($LASTEXITCODE -ne 0) {
    Write-Host "simulator_compare smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}

Write-Host "`n=== Simulator loop end-to-end ==="
$loopDir = Join-Path $build 'sim_loop_smoke'
$loopEstDir = Join-Path $build 'sim_loop_smoke_est'
$loopVideo = Join-Path $loopDir 'video\minimap.avi'
$loopEstimate = Join-Path $loopEstDir 'trajectory.jsonl'
& $simulatorExe --scenario loop --frames 201 --output-dir $loopDir
if ($LASTEXITCODE -ne 0) {
    Write-Host "simulator_main loop smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}
$loopPublisherOutput = & (Join-Path $build 'video_slam.exe') `
    --video $loopVideo --output-dir $loopEstDir 2>&1
$loopPublisherExit = $LASTEXITCODE
$loopPublisherOutput | ForEach-Object { Write-Host $_ }
if ($loopPublisherExit -ne 0) {
    Write-Host "video_slam loop smoke test FAILED (exit $loopPublisherExit)" -ForegroundColor Red
    exit $loopPublisherExit
}
if (-not (($loopPublisherOutput -join "`n") -match 'loop closures: [1-9]')) {
    Write-Host "video_slam loop smoke test produced no loop closures" -ForegroundColor Red
    exit 1
}
& (Join-Path $build 'simulator_compare.exe') --truth $loopDir `
    --estimate $loopEstimate --max-minimap-rmse-px 1.0 `
    --max-loop-error-px 2.0 `
    --output (Join-Path $build 'sim_loop_smoke_compare.json')
if ($LASTEXITCODE -ne 0) {
    Write-Host "simulator_compare loop smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}

Write-Host "`n=== Simulator noise end-to-end ==="
$noiseDir = Join-Path $build 'sim_noise_smoke'
$noiseEstDir = Join-Path $build 'sim_noise_smoke_est'
$noiseEstimate = Join-Path $noiseEstDir 'trajectory.jsonl'
$noiseReportPath = Join-Path $build 'sim_noise_smoke_compare.json'
& $simulatorExe --scenario straight --frames 40 --fps 15 --noise medium `
    --noise-seed 42 --output-dir $noiseDir
if ($LASTEXITCODE -ne 0) {
    Write-Host "simulator_main noise smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}
& (Join-Path $build 'video_slam.exe') `
    --video (Join-Path $noiseDir 'video\minimap.avi') --output-dir $noiseEstDir
if ($LASTEXITCODE -ne 0) {
    Write-Host "video_slam noise smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}
& (Join-Path $build 'simulator_compare.exe') --truth $noiseDir `
    --estimate $noiseEstimate --max-minimap-rmse-px 5.0 `
    --max-loop-error-px 3.0 --output $noiseReportPath
if ($LASTEXITCODE -ne 0) {
    Write-Host "simulator_compare noise smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}
$noiseReport = Get-Content -Raw -Encoding UTF8 $noiseReportPath | ConvertFrom-Json
if ($noiseReport.minimap.max_timestamp_diff_s -le 0.0 -or
    $noiseReport.minimap.max_timestamp_diff_s -gt 0.05) {
    Write-Host "noise timestamp jitter did not propagate as expected (max diff=$($noiseReport.minimap.max_timestamp_diff_s)s)" -ForegroundColor Red
    exit 1
}

Write-Host "`n=== Simulator follow_view / teleport scenarios ==="
$followDir = Join-Path $build 'sim_follow_smoke'
& $simulatorExe --scenario follow_view --frames 5 --width 320 --height 240 `
    --no-videos --output-dir $followDir
if ($LASTEXITCODE -ne 0) {
    Write-Host "simulator_main follow_view smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}
$followTruth = Get-Content -Raw -Encoding UTF8 (Join-Path $followDir 'truth\poses.jsonl')
if ($followTruth -notmatch '"minimap_mode":"follow"') {
    Write-Host "follow_view truth did not record follow minimap mode" -ForegroundColor Red
    exit 1
}
$teleportDir = Join-Path $build 'sim_teleport_smoke'
& $simulatorExe --scenario teleport --frames 70 --fps 15 --width 320 --height 240 `
    --no-videos --output-dir $teleportDir
if ($LASTEXITCODE -ne 0) {
    Write-Host "simulator_main teleport smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}
$teleportTruth = Get-Content -Raw -Encoding UTF8 (Join-Path $teleportDir 'truth\poses.jsonl')
if ($teleportTruth -notmatch '"segment_id":1') {
    Write-Host "teleport truth did not switch to segment 1" -ForegroundColor Red
    exit 1
}
Write-Host "[PASS] follow_view metadata and teleport segment switch"

Write-Host "`n=== Dual-stream Viewer smoke test ==="
& (Join-Path $PSScriptRoot 'viewer_smoke.ps1') -Dual -NoWindow -Seconds 8 -Frames 40
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

$synthVideo = Join-Path $build 'synth\game.avi'
if (Test-Path -LiteralPath $synthVideo) {
    Invoke-SlamTest 'Minimap pipeline test' (Join-Path $build 'minimap_test.exe') @($synthVideo)

    Write-Host "`n=== video_slam smoke test ==="
    $smokeDir = Join-Path $build 'smoke_video'
    & (Join-Path $build 'video_slam.exe') --video $synthVideo --frames 30 --output-dir $smokeDir
    if ($LASTEXITCODE -ne 0) {
        Write-Host "video_slam smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
        exit $LASTEXITCODE
    }
    foreach ($name in @('trajectory.jsonl', 'map_texture.png', 'map_texture_mask.png')) {
        $path = Join-Path $smokeDir $name
        if (-not (Test-Path -LiteralPath $path)) {
            Write-Host "video_slam smoke test missing output: $path" -ForegroundColor Red
            exit 1
        }
    }

    $synthMap = Join-Path $build 'synth\map.png'
    $synthCache = Join-Path $build 'synth\features4096.bin'
    if ((Test-Path -LiteralPath $synthMap) -and
        (Test-Path -LiteralPath $synthCache)) {
        Write-Host "`n=== slam_main delayed observation smoke test ==="
        $delayedOutput = & (Join-Path $build 'slam_main.exe') `
            --video $synthVideo --map $synthMap --cache $synthCache `
            --frames 15 --no-vo --no-graph --minimap-delay 0.2
        $delayedOutput | ForEach-Object { Write-Host $_ }
        if ($LASTEXITCODE -ne 0) {
            Write-Host "slam_main delayed smoke test FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
            exit $LASTEXITCODE
        }
        if (-not ($delayedOutput -match 'Delayed EKF: applied=')) {
            Write-Host "slam_main delayed smoke test missing Delayed EKF summary" -ForegroundColor Red
            exit 1
        }
    }
} else {
    Invoke-SlamTest 'Minimap pipeline test' (Join-Path $build 'minimap_test.exe')
}
