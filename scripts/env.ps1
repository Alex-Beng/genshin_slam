$ErrorActionPreference = 'Stop'

$deps = if ($env:SLAM_DEPS_DIR) {
    $env:SLAM_DEPS_DIR
} else {
    'D:\Path'
}

$runtimePaths = @(
    (Join-Path $deps 'msys64\ucrt64\bin'),
    (Join-Path $deps 'opencv\x64\mingw\bin')
)

foreach ($path in $runtimePaths) {
    if (-not (Test-Path -LiteralPath $path)) {
        throw "Missing dependency path: $path"
    }
}

$env:SLAM_DEPS_DIR = $deps
$env:Path = (($runtimePaths -join ';') + ';' + $env:Path)

Write-Host "SLAM environment ready ($deps)"
