$ErrorActionPreference = 'Stop'

. (Join-Path $PSScriptRoot 'env.ps1')

& .\build\mock_test.exe
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& .\build\graph_test.exe
exit $LASTEXITCODE
