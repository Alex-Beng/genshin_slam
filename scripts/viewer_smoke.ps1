param(
    [string]$Video = "",
    [int]$Port = 0,
    [double]$Seconds = 8,
    [int]$Frames = 300,
    [switch]$NoWindow,
    [switch]$Dual
)

$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
$build = Join-Path $root 'build'
. (Join-Path $PSScriptRoot 'env.ps1')

$viewerExe = Join-Path $build 'socket_viewer.exe'
$slamExe = Join-Path $build 'video_slam.exe'
$simulatorExe = Join-Path $build 'simulator_main.exe'
$required = @($viewerExe, $slamExe)
if ($Dual) { $required += $simulatorExe }
foreach ($exe in $required) {
    if (-not (Test-Path -LiteralPath $exe)) {
        throw "Missing $exe; run scripts\build.ps1 first"
    }
}

if (-not $Dual -and -not $Video) {
    $candidates = @(
        (Join-Path $build 'test_videos\genshin_bilibili_run.mp4'),
        (Join-Path $build 'test_videos\genshin_explore_30s.mp4'),
        (Join-Path $build 'synth\game.avi')
    )
    foreach ($candidate in $candidates) {
        if (Test-Path -LiteralPath $candidate) {
            $Video = $candidate
            break
        }
    }
}
if (-not $Dual -and (-not $Video -or -not (Test-Path -LiteralPath $Video))) {
    throw 'No test video found; run scripts\fetch_test_videos.ps1 or pass -Video <path>'
}

function Get-FreeTcpPort {
    $listener = New-Object System.Net.Sockets.TcpListener(
        [System.Net.IPAddress]::Loopback, 0)
    $listener.Start()
    $freePort = ([System.Net.IPEndPoint]$listener.LocalEndpoint).Port
    $listener.Stop()
    return $freePort
}

function Start-CapturedProcess {
    param(
        [string]$Exe,
        [string[]]$Arguments,
        [bool]$Hidden = $true
    )
    $argLine = ($Arguments | ForEach-Object {
        if ($_ -match '\s') { '"' + $_ + '"' } else { $_ }
    }) -join ' '
    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = $Exe
    $psi.Arguments = $argLine
    $psi.UseShellExecute = $false
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.CreateNoWindow = $Hidden
    $process = [System.Diagnostics.Process]::Start($psi)
    return [pscustomobject]@{
        Process = $process
        StdoutTask = $process.StandardOutput.ReadToEndAsync()
        StderrTask = $process.StandardError.ReadToEndAsync()
    }
}

if ($Dual) {
    if ($Port -le 0) { $Port = Get-FreeTcpPort }
    do {
        $TruthPort = Get-FreeTcpPort
    } while ($TruthPort -eq $Port)
} elseif ($Port -le 0) {
    $Port = Get-FreeTcpPort
}

$outputDir = Join-Path $build $(if ($Dual) { 'viewer_dual_smoke' } else { 'viewer_smoke' })
$publisherDir = Join-Path $outputDir 'publisher_output'
New-Item -ItemType Directory -Force -Path $outputDir | Out-Null
New-Item -ItemType Directory -Force -Path $publisherDir | Out-Null

$renderPath = Join-Path $outputDir 'viewer.png'
$viewerOut = Join-Path $outputDir 'viewer.log'
foreach ($path in @($renderPath, $viewerOut)) {
    if (Test-Path -LiteralPath $path) {
        Remove-Item -LiteralPath $path -Force
    }
}

if ($Dual) {
    $dualFrames = [Math]::Min([Math]::Max($Frames, 10), 40)
    $mediaDir = Join-Path $outputDir 'truth_media'
    $truthDir = Join-Path $outputDir 'truth_output'
    $estimatorDir = Join-Path $outputDir 'estimate_output'
    $truthLog = Join-Path $outputDir 'truth.log'
    foreach ($path in @($truthLog, $viewerOut)) {
        if (Test-Path -LiteralPath $path) {
            Remove-Item -LiteralPath $path -Force
        }
    }

    Write-Host "Generating dual-stream simulator media ($dualFrames frames)..."
    & $simulatorExe --scenario straight --frames $dualFrames --fps 15 `
        --output-dir $mediaDir
    if ($LASTEXITCODE -ne 0) {
        Write-Host "Dual-stream media generation FAILED (exit $LASTEXITCODE)" -ForegroundColor Red
        exit $LASTEXITCODE
    }
    $Video = Join-Path $mediaDir 'video\minimap.avi'
    if (-not (Test-Path -LiteralPath $Video)) {
        Write-Host "Dual-stream simulator video missing: $Video" -ForegroundColor Red
        exit 1
    }

    $viewerArgs = @(
        '--host', '127.0.0.1',
        '--port', "$Port",
        '--truth-host', '127.0.0.1',
        '--truth-port', "$TruthPort",
        '--seconds', "$Seconds",
        '--render', $renderPath
    )
    if (-not $NoWindow) {
        $viewerArgs += '--window'
    }

    Write-Host "Dual-stream Viewer smoke test"
    Write-Host "Estimate port: $Port, truth port: $TruthPort, frames: $dualFrames, duration: ${Seconds}s, window: $(-not $NoWindow)"

    $viewerHandle = Start-CapturedProcess $viewerExe $viewerArgs (-not $NoWindow)
    Start-Sleep -Milliseconds 700

    $truthArgs = @(
        '--scenario', 'straight',
        '--frames', "$dualFrames",
        '--fps', '15',
        '--no-videos',
        '--output-dir', $truthDir,
        '--publish-port', "$TruthPort",
        '--publish-frame', 'local_minimap',
        '--realtime',
        '--publish-linger-ms', '3000'
    )
    $truthHandle = Start-CapturedProcess $simulatorExe $truthArgs

    $publisherArgs = @(
        '--video', $Video,
        '--frames', "$dualFrames",
        '--output-dir', $estimatorDir,
        '--publish-port', "$Port",
        '--publish-linger-ms', '3000',
        '--no-loop',
        '--realtime'
    )
    $publisherOutput = & $slamExe @publisherArgs 2>&1
    $publisherExit = $LASTEXITCODE
    $publisherOutput | ForEach-Object { Write-Host $_ }
    $publisherText = $publisherOutput -join "`n"

    $timeoutMs = [int](($Seconds + 15) * 1000)
    $truthProc = $truthHandle.Process
    $truthProc.WaitForExit($timeoutMs) | Out-Null
    if (-not $truthProc.HasExited) {
        try { $truthProc.Kill() } catch {}
        $truthExit = 1
        $truthExitDetail = 'timeout'
    } else {
        $truthProc.WaitForExit()
        $truthExit = $truthProc.ExitCode
        $truthExitDetail = "exit=$truthExit"
    }

    $viewerProc = $viewerHandle.Process
    $viewerProc.WaitForExit($timeoutMs) | Out-Null
    if (-not $viewerProc.HasExited) {
        try { $viewerProc.Kill() } catch {}
        $viewerExit = 1
        $viewerExitDetail = 'timeout'
    } else {
        $viewerProc.WaitForExit()
        $viewerExit = $viewerProc.ExitCode
        $viewerExitDetail = "exit=$viewerExit"
    }

    $truthText = $truthHandle.StdoutTask.Result
    $truthErrText = $truthHandle.StderrTask.Result
    $viewerText = $viewerHandle.StdoutTask.Result
    $viewerErrText = $viewerHandle.StderrTask.Result
    Set-Content -LiteralPath $truthLog -Value $truthText -Encoding UTF8
    Set-Content -LiteralPath $viewerOut -Value $viewerText -Encoding UTF8
    $truthText | Write-Host
    if ($truthErrText) { $truthErrText | Write-Host }
    $viewerText | Write-Host
    if ($viewerErrText) { $viewerErrText | Write-Host }

    $estFinal = [regex]::Match($viewerText,
        '\[viewer\] final\s+state=[^\r\n]*frame=local_minimap[^\r\n]*traj=(\d+)')
    $truthFinal = [regex]::Match($viewerText,
        '\[viewer\] final\s+truth state=[^\r\n]*frame=local_minimap[^\r\n]*traj=(\d+)')
    $estTraj = if ($estFinal.Success) { [int]$estFinal.Groups[1].Value } else { 0 }
    $truthTraj = if ($truthFinal.Success) { [int]$truthFinal.Groups[1].Value } else { 0 }

    $checks = @(
        @{ Name = 'truth publisher exited cleanly'; Ok = ($truthExit -eq 0); Detail = $truthExitDetail },
        @{ Name = 'estimate publisher exited cleanly'; Ok = ($publisherExit -eq 0); Detail = "exit=$publisherExit" },
        @{ Name = 'viewer exited cleanly'; Ok = ($viewerExit -eq 0); Detail = $viewerExitDetail },
        @{ Name = 'truth publisher saw viewer'; Ok = ($truthText -match 'clients_total=[1-9]') },
        @{ Name = 'estimate publisher saw viewer'; Ok = ($publisherText -match 'clients_total=[1-9]') },
        @{ Name = 'viewer received estimate stream'; Ok = ($estFinal.Success -and $estTraj -gt 0); Detail = "traj=$estTraj" },
        @{ Name = 'viewer received truth stream'; Ok = ($truthFinal.Success -and $truthTraj -gt 0); Detail = "traj=$truthTraj" },
        @{ Name = 'viewer rendered dual PNG'; Ok = ((Test-Path -LiteralPath $renderPath) -and ((Get-Item -LiteralPath $renderPath).Length -gt 0)) }
    )
    if (-not $NoWindow) {
        $checks += @{ Name = 'viewer window opened'; Ok = ($viewerText -match 'Window: opened') }
    }

    $failed = $false
    foreach ($item in $checks) {
        $suffix = if ($item.Detail) { " ($($item.Detail))" } else { '' }
        Write-Host ("[{0}] {1}{2}" -f $(if ($item.Ok) { 'PASS' } else { 'FAIL' }), $item.Name, $suffix)
        if (-not $item.Ok) { $failed = $true }
    }
    if ($failed) {
        Write-Host 'Dual-stream Viewer smoke test FAILED' -ForegroundColor Red
        exit 1
    }
    Write-Host "Dual-stream Viewer smoke test PASSED. Render: $renderPath"
    exit 0
}

$viewerArgs = @(
    '--host', '127.0.0.1',
    '--port', "$Port",
    '--seconds', "$Seconds",
    '--render', $renderPath
)
if (-not $NoWindow) {
    $viewerArgs += '--window'
}

Write-Host "Viewer smoke test: $Video"
Write-Host "Port: $Port, frames: $Frames, duration: ${Seconds}s, window: $(-not $NoWindow)"

$viewerArgLine = ($viewerArgs | ForEach-Object {
    if ($_ -match '\s') { '"' + $_ + '"' } else { $_ }
}) -join ' '
$psi = New-Object System.Diagnostics.ProcessStartInfo
$psi.FileName = $viewerExe
$psi.Arguments = $viewerArgLine
$psi.UseShellExecute = $false
$psi.RedirectStandardOutput = $true
$psi.RedirectStandardError = $true
$psi.CreateNoWindow = $false
$viewerProc = [System.Diagnostics.Process]::Start($psi)
$viewerOutTask = $viewerProc.StandardOutput.ReadToEndAsync()
$viewerErrTask = $viewerProc.StandardError.ReadToEndAsync()
Start-Sleep -Milliseconds 700

$publisherArgs = @(
    '--video', $Video,
    '--frames', "$Frames",
    '--output-dir', $publisherDir,
    '--publish-port', "$Port",
    '--publish-linger-ms', '2500',
    '--no-loop'
)
$publisherOutput = & $slamExe @publisherArgs 2>&1
$publisherExit = $LASTEXITCODE
$publisherOutput | ForEach-Object { Write-Host $_ }
$publisherText = $publisherOutput -join "`n"

$timeoutMs = [int](($Seconds + 10) * 1000)
$viewerProc.WaitForExit($timeoutMs) | Out-Null
if (-not $viewerProc.HasExited) {
    try { $viewerProc.Kill() } catch {}
    $viewerExit = 1
    $viewerExitDetail = 'timeout'
} else {
    $viewerProc.WaitForExit()
    $viewerExit = $viewerProc.ExitCode
    $viewerExitDetail = "exit=$viewerExit"
}

$viewerText = $viewerOutTask.Result
$viewerErrText = $viewerErrTask.Result
Set-Content -LiteralPath $viewerOut -Value $viewerText -Encoding UTF8
$viewerText | Write-Host
if ($viewerErrText) { $viewerErrText | Write-Host }

$checks = @(
    @{ Name = 'publisher exited cleanly'; Ok = ($publisherExit -eq 0); Detail = "exit=$publisherExit" },
    @{ Name = 'viewer exited cleanly'; Ok = ($viewerExit -eq 0); Detail = $viewerExitDetail },
    @{ Name = 'viewer connected to publisher'; Ok = ($publisherText -match 'clients_total=[1-9]') },
    @{ Name = 'viewer received messages'; Ok = ($viewerText -match 'msgs=[1-9]') },
    @{ Name = 'viewer rendered PNG'; Ok = ((Test-Path -LiteralPath $renderPath) -and ((Get-Item -LiteralPath $renderPath).Length -gt 0)) }
)
if (-not $NoWindow) {
    $checks += @{ Name = 'viewer window opened'; Ok = ($viewerText -match 'Window: opened') }
}

$failed = $false
foreach ($item in $checks) {
    $suffix = if ($item.Detail) { " ($($item.Detail))" } else { '' }
    Write-Host ("[{0}] {1}{2}" -f $(if ($item.Ok) { 'PASS' } else { 'FAIL' }), $item.Name, $suffix)
    if (-not $item.Ok) { $failed = $true }
}

if ($failed) {
    Write-Host 'Viewer smoke test FAILED' -ForegroundColor Red
    exit 1
}
Write-Host "Viewer smoke test PASSED. Render: $renderPath"
