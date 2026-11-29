$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot
$work = Join-Path $root ("build/blaze-logs/test-" + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $work -Force | Out-Null
$runner = Join-Path $PSScriptRoot 'blaze-bench.ps1'
$prefix = '11-28 14:00:00.003  1100  1101 I BioBuzzBlazeTiming: '
$raw = Join-Path $work 'fixture.log'

function Write-Fixture([string[]]$Messages) {
    $Messages | ForEach-Object { "$prefix$_" } | Set-Content -LiteralPath $raw -Encoding ASCII
}

function Run-Fixture([string]$Name, [int]$Expected) {
    $out = Join-Path $work $Name
    & powershell -NoProfile -ExecutionPolicy Bypass -File $runner -LogPath $raw -OutputDirectory $out -Warmup 1 -Samples 2 -Runs 2 | Out-Null
    if ($LASTEXITCODE -ne $Expected) { throw "$Name returned $LASTEXITCODE, expected $Expected" }
    $out
}

$startFast = 'event=start run=111 profile=FAST_D2'
$fast = 'event=sample run=111 profile=FAST_D2 pose_backend=native pose_fresh=yes shooter_backend=native'
$startSdk = 'event=start run=222 profile=SDK'
$sdk = 'event=sample run=222 profile=SDK pose_backend=sdk shooter_backend=sdk'
$good = @(
    $startFast,
    "$fast drive_hz=1 pinpoint_hz=1 shooter_hz=1 pin_timeout=0",
    "$fast drive_hz=100 pinpoint_hz=190 shooter_hz=380 read_queue_peak_us=500 pin_timeout=0",
    "$fast drive_hz=120 pinpoint_hz=210 shooter_hz=420 read_queue_peak_us=700 pin_timeout=0",
    'event=end run=111',
    $startSdk,
    "$sdk drive_hz=1 shooter_hz=1",
    "$sdk drive_hz=50 shooter_hz=50",
    "$sdk drive_hz=60 shooter_hz=60",
    'event=end run=222'
)
Write-Fixture $good
$out = Run-Fixture 'pass' 0
$rows = @(Import-Csv (Join-Path $out 'samples.csv'))
if ($rows.Count -ne 4 -or $rows[0].drive_hz -ne '100' -or $rows[2].profile -ne 'SDK') {
    throw 'Expected two clean measured windows per profile, excluding warm-up.'
}
$summary = Get-Content (Join-Path $out 'summary.md') -Raw
if ($summary -notmatch 'FAST_D2 \| 110\.0 \| 200\.0 \| 400\.0 \| 700') {
    throw 'Expected correct medians and peak.'
}

$bad = $good.Clone()
$bad[3] = "$fast drive_hz=120 pinpoint_hz=0 shooter_hz=0 pin_timeout=3" -replace 'pose_fresh=yes', 'pose_fresh=no'
Write-Fixture $bad[0..($bad.Count - 2)]
$out = Run-Fixture 'fail' 1
$summary = Get-Content (Join-Path $out 'summary.md') -Raw
foreach ($message in 'native pose missing or stale','native flywheel feedback missing','pin_timeout increased by 3','missing STOP cleanup marker') {
    if (!$summary.Contains($message)) { throw "Missing expected finding $message" }
}
Write-Host 'Bench report fixtures passed.'
