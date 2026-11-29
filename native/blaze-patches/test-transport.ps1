$ErrorActionPreference = 'Stop'

$wrapper = Join-Path $PSScriptRoot 'transport-tests.rs'
$prepared = Join-Path $PSScriptRoot '../pedro-blaze/build/blaze_ftc/src/threads/tracked_io.rs'
if (!(Test-Path -LiteralPath $prepared)) {
    throw 'Run :TeamCode:preparePedroBlazeSource -PpedroBlaze=true first.'
}
$binary = Join-Path ([IO.Path]::GetTempPath()) ('biobuzz-transport-' + [guid]::NewGuid().ToString('N') + '.exe')
try {
    & rustc --edition 2024 --test $wrapper -o $binary
    if ($LASTEXITCODE -ne 0) { throw "rustc exited with $LASTEXITCODE" }
    & $binary
    if ($LASTEXITCODE -ne 0) { throw "Transport fixtures exited with $LASTEXITCODE" }
} finally {
    if (Test-Path -LiteralPath $binary) { Remove-Item -LiteralPath $binary }
}
