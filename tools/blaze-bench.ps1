[CmdletBinding()]
param(
    [string]$Apk,
    [string]$Serial,
    [string]$LogPath,
    [string]$OutputDirectory,
    [ValidateRange(1, 20)][int]$Runs = 1,
    [ValidateRange(0, 30)][int]$Warmup = 5,
    [ValidateRange(1, 120)][int]$Samples = 12,
    [ValidateRange(10, 1800)][int]$TimeoutSeconds = 240,
    [switch]$PoseOnly
)

$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot
if (!$OutputDirectory) {
    $stamp = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
    $OutputDirectory = Join-Path $root "build/blaze-logs/$stamp"
}
New-Item -ItemType Directory -Path $OutputDirectory -Force | Out-Null
$OutputDirectory = (Resolve-Path -LiteralPath $OutputDirectory).Path
$requiredSamples = $Warmup + $Samples

function Read-BenchLog([string[]]$Lines) {
    $sessions = [ordered]@{}
    foreach ($line in $Lines) {
        if ($line -notmatch 'BioBuzzBlazeTiming\s*:\s*event=(start|sample|end)\s+run=(-?\d+)\b') { continue }
        $event, $id = $Matches[1], $Matches[2]
        if ($event -eq 'start') {
            if ($line -notmatch '\bprofile=(\w+)') { continue }
            $sessions[$id] = [pscustomobject]@{
                Id = $id; Profile = $Matches[1]; Ended = $false
                Rows = [Collections.Generic.List[object]]::new()
            }
        } elseif ($sessions.Contains($id)) {
            $session = $sessions[$id]
            if ($event -eq 'end') {
                $session.Ended = $true
            } elseif (!$session.Ended) {
                $fields = @{}
                foreach ($pair in [regex]::Matches($line, '(\w+)=([^\s]+)')) {
                    $fields[$pair.Groups[1].Value] = $pair.Groups[2].Value
                }
                if ($fields.profile -eq $session.Profile -and $fields.drive_hz -match '^\d+(\.\d+)?$') {
                    $session.Rows.Add($fields)
                }
            }
        }
    }
    $sessions.Values
}

function Read-Lines([string]$Path) {
    @(Get-Content -LiteralPath $Path)
}

function Get-Numbers($Rows, [string]$Key) {
    foreach ($row in $Rows) {
        $number = 0.0
        if ($row.ContainsKey($Key) -and [double]::TryParse(
            $row[$Key], [Globalization.NumberStyles]::Float,
            [Globalization.CultureInfo]::InvariantCulture, [ref]$number)) { $number }
    }
}

function Format-Median($Rows, [string]$Key) {
    $values = @(Get-Numbers $Rows $Key | Sort-Object)
    if (!$values.Count) { return '-' }
    $values[[math]::Floor(($values.Count - 1) / 2) .. [math]::Ceiling(($values.Count - 1) / 2)] |
        Measure-Object -Average | ForEach-Object { $_.Average.ToString('0.0', [Globalization.CultureInfo]::InvariantCulture) }
}

function Format-Maximum($Rows, [string]$Key) {
    $values = @(Get-Numbers $Rows $Key)
    if (!$values.Count) { return '-' }
    ($values | Measure-Object -Maximum).Maximum
}

$captureFailed = $false
if ($LogPath) {
    if ($Apk -or $Serial) { throw 'Use -LogPath by itself for offline analysis.' }
    $LogPath = (Resolve-Path -LiteralPath $LogPath).Path
    $lines = Read-Lines $LogPath
} else {
    $adb = (Get-Command adb -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source
    $devices = @(& $adb devices)
    if ($LASTEXITCODE) { throw 'adb devices failed.' }
    $available = @($devices | ForEach-Object { if ($_ -match '^(\S+)\s+device\s*$') { $Matches[1] } })
    if (!$Serial -and $available.Count -eq 1) { $Serial = $available[0] }
    if (!$Serial -or $available -notcontains $Serial) {
        throw "Connect and authorize the Control Hub. If multiple devices are connected, pass -Serial. adb devices: $($devices -join ' ')"
    }
    if ($Apk) {
        $apkFile = (Resolve-Path -LiteralPath $Apk).Path
        & $adb -s $Serial install -r $apkFile
        if ($LASTEXITCODE) { throw 'APK install failed.' }
    }
    $LogPath = Join-Path $OutputDirectory 'robot.log'
    $stderr = Join-Path $OutputDirectory 'adb.log'
    $capture = Start-Process -FilePath $adb -ArgumentList @(
        '-s', $Serial, 'logcat', '-T', '1', '-v', 'threadtime',
        '-s', 'BioBuzzBlazeTiming:I', 'AndroidRuntime:E', '*:S'
    ) -RedirectStandardOutput $LogPath -RedirectStandardError $stderr -WindowStyle Hidden -PassThru
    $announced = @{}
    $readyToStop = @{}
    $clock = [Diagnostics.Stopwatch]::StartNew()
    try {
        Write-Host "Capturing $Runs run(s). On the Driver Station, INIT and START Biobuzz Teleop."
        while ($clock.Elapsed.TotalSeconds -lt $TimeoutSeconds) {
            $capture.Refresh()
            if ($capture.HasExited) {
                Write-Warning "ADB capture exited early. See $stderr"
                $captureFailed = $true
                break
            }
            $sessions = @(Read-BenchLog (Read-Lines $LogPath))
            foreach ($session in $sessions) {
                if (!$announced.ContainsKey($session.Id)) {
                    Write-Host "$($session.Profile) started. Set the test workload now, then hold it until prompted."
                    $announced[$session.Id] = $true
                }
                if (!$session.Ended -and $session.Rows.Count -ge $requiredSamples -and !$readyToStop.ContainsKey($session.Id)) {
                    Write-Host 'Samples captured. Press STOP now and verify the outputs stop. Restart for another requested run.'
                    $readyToStop[$session.Id] = $true
                }
            }
            if (@($sessions | Where-Object Ended).Count -ge $Runs) { break }
            Start-Sleep -Milliseconds 500
        }
    } finally {
        if (!$capture.HasExited) { Stop-Process -InputObject $capture -ErrorAction SilentlyContinue }
        $capture.WaitForExit()
        $capture.Dispose()
    }
    $lines = Read-Lines $LogPath
}

$sessions = @(Read-BenchLog $lines)
$fail = $captureFailed -or $sessions.Count -lt $Runs
$issues = [Collections.Generic.List[string]]::new()
if ($captureFailed) { $issues.Add('ADB capture exited unexpectedly.') }
if ($sessions.Count -lt $Runs) { $issues.Add("Found $($sessions.Count) of $Runs requested run(s).") }
if ($lines -match 'Process: com\.qualcomm\.ftcrobotcontroller\b') {
    $fail = $true
    $issues.Add('An AndroidRuntime crash named the Robot Controller process. Review the raw log.')
}
$csv = [Collections.Generic.List[object]]::new()
$summary = [Collections.Generic.List[string]]::new()
$summary.Add('# BioBuzz bench report')
$summary.Add('')
$summary.Add('| Run | Profile | Drive median Hz | Native pose median Hz | Shooter median Hz | Peak queue us | Peak drive period us | Checks |')
$summary.Add('| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |')
$index = 0
foreach ($session in $sessions) {
    $index++
    $notes = [Collections.Generic.List[string]]::new()
    $measured = @($session.Rows | Select-Object -Skip $Warmup -First $Samples)
    if (!$session.Ended) { $notes.Add('missing STOP cleanup marker') }
    if ($measured.Count -lt $Samples) { $notes.Add("only $($measured.Count)/$Samples measured windows") }
    $fast = $session.Profile -like 'FAST_*'
    if ($fast -and $measured.Count) {
        $stale = @($measured | Where-Object {
            $_.pose_backend -ne 'native' -or $_.pose_fresh -ne 'yes' -or
                !(Get-Numbers @( $_ ) 'pinpoint_hz' | Where-Object { $_ -gt 0 })
        }).Count
        if ($stale) { $notes.Add("native pose missing or stale in $stale window(s)") }
        if (!$PoseOnly) {
            $shooterMissing = @($measured | Where-Object {
                $_.shooter_backend -ne 'native' -or !(Get-Numbers @( $_ ) 'shooter_hz' | Where-Object { $_ -gt 0 })
            }).Count
            if ($shooterMissing) { $notes.Add("native flywheel feedback missing in $shooterMissing window(s)") }
        }
        foreach ($counter in 'pin_timeout', 'pin_rejected', 'bulk_timeout', 'reads_dropped') {
            $eligible = if ($Warmup) { @($session.Rows[$Warmup - 1]) + $measured } else { $measured }
            $values = @(Get-Numbers $eligible $counter)
            if ($values.Count -gt 1 -and $values[-1] -gt $values[0]) {
                $notes.Add("$counter increased by $($values[-1] - $values[0])")
            }
        }
    }
    if ($measured.Count -and !(Get-Numbers $measured 'drive_hz' | Where-Object { $_ -gt 0 })) {
        $notes.Add('no active drive-loop samples')
    }
    if ($notes.Count) { $fail = $true }
    $check = if ($notes.Count) { $notes -join ', ' } else { 'Captured' }
    $drive = Format-Median $measured 'drive_hz'
    $pose = Format-Median $measured 'pinpoint_hz'
    $shooter = Format-Median $measured 'shooter_hz'
    $queue = Format-Maximum $measured 'read_queue_peak_us'
    $period = Format-Maximum $measured 'drive_peak_us'
    $summary.Add("| $index | $($session.Profile) | $drive | $pose | $shooter | $queue | $period | $check |")
    $rowNumber = 0
    foreach ($sample in $measured) {
        $rowNumber++
        $row = [ordered]@{ run = $session.Id; profile = $session.Profile; window = $rowNumber }
        foreach ($key in 'pose_backend','pose_fresh','shooter_backend','drive_hz','gamepad_hz','pinpoint_hz','shooter_hz',
                         'drive_peak_us','submit_peak_us','pose_age_us','pin_timeout','pin_rejected','pin_retry',
                         'bulk_timeout','bulk_ignored','reads_dispatched','reads_dropped','read_queue_peak_us',
                         'bulk_reply_peak_us','scheduler_peak_us','bulk_control_peak_us') {
            $row[$key] = $sample[$key]
        }
        $csv.Add([pscustomobject]$row)
    }
}
$summary.Add('')
foreach ($issue in $issues) { $summary.Add("- $issue") }
$summary.Add('A STOP marker means software cleanup returned. Verify actual wheel and flywheel behavior at the robot.')
$summary.Add('Each row summarizes the measured windows after warm-up. The peak columns are maxima, in microseconds.')
$summary.Add("Raw log: $LogPath")
$report = Join-Path $OutputDirectory 'summary.md'
$summary | Set-Content -LiteralPath $report -Encoding UTF8
if ($csv.Count) { $csv | Export-Csv -LiteralPath (Join-Path $OutputDirectory 'samples.csv') -NoTypeInformation }
Write-Host ($summary -join [Environment]::NewLine)
Write-Host "Report saved to $report"
if ($fail) { exit 1 }
