param(
    [string]$OutputDir = "",
    [switch]$Force
)

$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
if (-not $OutputDir) {
    $OutputDir = Join-Path $root 'build\test_videos'
}
$toolsDir = Join-Path $root 'build\tools'
New-Item -ItemType Directory -Force -Path $OutputDir | Out-Null
New-Item -ItemType Directory -Force -Path $toolsDir | Out-Null

$ffmpeg = Get-Command ffmpeg -ErrorAction SilentlyContinue
if (-not $ffmpeg) {
    throw 'ffmpeg was not found in PATH; install ffmpeg to clip test videos'
}

$ytDlp = Join-Path $toolsDir 'yt-dlp.exe'
if (-not (Test-Path -LiteralPath $ytDlp)) {
    Write-Host "Downloading yt-dlp to $ytDlp ..."
    & curl.exe -L --fail --max-time 300 -o $ytDlp `
        'https://github.com/yt-dlp/yt-dlp/releases/latest/download/yt-dlp.exe'
    if ($LASTEXITCODE -ne 0) {
        throw "Failed to download yt-dlp (exit $LASTEXITCODE)"
    }
}

$failures = @()

function Get-BilibiliClip {
    param(
        [string]$Name,
        [string]$Url,
        [string]$Section
    )
    $target = Join-Path $OutputDir "$Name.mp4"
    if ((Test-Path -LiteralPath $target) -and -not $Force) {
        Write-Host "Skip existing $target"
        return
    }
    Write-Host "Downloading $Name from $Url ($Section) ..."
    $template = Join-Path $OutputDir "$Name.%(ext)s"
    & $ytDlp --no-warnings --no-progress --retries 3 `
        -f 'bestvideo[height<=1080][vcodec^=avc1]/bestvideo[height<=1080][ext=mp4]' `
        --download-sections $Section `
        -o $template $Url
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $target)) {
        $script:failures += $Name
        Write-Host "Failed to download $Name" -ForegroundColor Red
    }
}

Get-BilibiliClip -Name 'genshin_bilibili_run' `
    -Url 'https://www.bilibili.com/video/BV16j411174E/' -Section '*5-35'
Get-BilibiliClip -Name 'genshin_explore_30s' `
    -Url 'https://www.bilibili.com/video/BV17Z42187HZ/' -Section '*5-35'

$archiveTarget = Join-Path $OutputDir 'yaoyao_showcase_20s.mp4'
if (-not (Test-Path -LiteralPath $archiveTarget) -or $Force) {
    Write-Host "Downloading yaoyao_showcase_20s from archive.org ..."
    $archiveUrl = 'https://archive.org/download/genshinimpactyaoyaogameplay/redditsave.com_yao_yao_attack_skills_and_idle_showcase-lyrgptyskx4a1.mp4'
    & ffmpeg -hide_banner -loglevel error -y -ss 5 -i $archiveUrl -t 20 `
        -c:v libx264 -preset veryfast -crf 25 -an -pix_fmt yuv420p $archiveTarget
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $archiveTarget)) {
        $failures += 'yaoyao_showcase_20s'
        Write-Host 'Failed to download yaoyao_showcase_20s' -ForegroundColor Red
    }
} else {
    Write-Host "Skip existing $archiveTarget"
}

Write-Host "`nTest videos in ${OutputDir}:"
Get-ChildItem -LiteralPath $OutputDir -Filter '*.mp4' |
    Select-Object Name, @{Name = 'SizeMB'; Expression = { [math]::Round($_.Length / 1MB, 2) } } |
    Format-Table -AutoSize

Write-Host 'Third-party public videos are downloaded for local smoke testing only.'
if ($failures.Count -gt 0) {
    Write-Host "Failed downloads: $($failures -join ', ')" -ForegroundColor Red
    exit 1
}
