$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'env.ps1')

cmake --preset msys2-ucrt64
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

cmake --build --preset msys2-ucrt64
exit $LASTEXITCODE
