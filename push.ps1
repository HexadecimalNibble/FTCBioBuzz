# Deployment workflow adapted from https://github.com/BeepBot99/CodeBloodedBiobuzzV1/blob/ba25f74ef4e0efbd0348bda2856183dd174d5795/push.bat
[CmdletBinding()]
param(
    [ValidateNotNullOrEmpty()][string]$RobotSsid = '25620-C-RC',
    [ValidateNotNullOrEmpty()][string]$WifiProfile = $RobotSsid,
    [string]$WifiInterface,
    [ValidatePattern('^(?:[a-zA-Z0-9][a-zA-Z0-9.-]*|\[[a-fA-F0-9:]+\]):\d{1,5}$')]
    [string]$RobotAddress = '192.168.43.1:5555',
    [ValidateRange(1, 120)][int]$TimeoutSeconds = 20,
    [switch]$SkipWifi,
    [switch]$Full,
    [switch]$Help
)

$ErrorActionPreference = 'Stop'

if ($Help) {
    Write-Host 'Usage: push.bat [-Full] [-SkipWifi] [-RobotSsid SSID] [-WifiProfile PROFILE]'
    Write-Host '                [-WifiInterface NAME] [-RobotAddress HOST:PORT] [-TimeoutSeconds N]'
    Write-Host 'Hot reloads TeamCode with Sloth by default. Use -Full to install the Robot Controller APK.'
    exit 0
}

function Find-Adb {
    $sdkPaths = @($env:ANDROID_HOME, $env:ANDROID_SDK_ROOT, "$env:LOCALAPPDATA\Android\Sdk")
    $localProperties = Join-Path $PSScriptRoot 'local.properties'
    if (Test-Path -LiteralPath $localProperties -PathType Leaf) {
        $sdkSetting = Select-String -LiteralPath $localProperties -Pattern '^sdk\.dir\s*=\s*(.*)$' | Select-Object -First 1
        if ($sdkSetting) {
            $sdkPaths = @($sdkSetting.Matches[0].Groups[1].Value.Replace('\:', ':').Replace('\\', '\')) + $sdkPaths
        }
    }

    foreach ($sdk in $sdkPaths) {
        if (!$sdk) { continue }
        $candidate = Join-Path $sdk 'platform-tools\adb.exe'
        if (Test-Path -LiteralPath $candidate -PathType Leaf) { return $candidate }
    }

    $adb = Get-Command adb.exe -CommandType Application -ErrorAction SilentlyContinue
    if ($adb) { return $adb.Source }

    throw 'ADB was not found. Install Android SDK Platform-Tools in Android Studio or add adb.exe to PATH.'
}

function Get-WifiAdapters {
    $output = & netsh.exe wlan show interfaces
    if ($LASTEXITCODE -ne 0) { throw "Could not read Wi-Fi interfaces.`n$($output -join "`n")" }

    $adapter = $null
    $adapters = foreach ($line in $output) {
        if ($line -match '^\s*Name\s*:\s*(.+?)\s*$') {
            $adapter = [pscustomobject]@{ Name = $Matches[1]; State = ''; SSID = ''; Profile = '' }
            $adapter
        } elseif ($adapter -and $line -match '^\s*(State|SSID|Profile)\s*:\s*(.*?)\s*$') {
            $adapter.($Matches[1]) = $Matches[2]
        }
    }

    if (!$adapters) { throw "Could not identify a Wi-Fi interface. Connect manually and use -SkipWifi.`n$($output -join "`n")" }
    $adapters
}

function Connect-Wifi($Name, $Profile, $Ssid) {
    Write-Host "Connecting '$Name' to '$Ssid'..."
    & netsh.exe wlan connect "name=$Profile" "ssid=$Ssid" "interface=$Name"
    if ($LASTEXITCODE -ne 0) { throw "Could not connect to '$Ssid'. Check that Windows has a saved profile named '$Profile'." }

    $timer = [Diagnostics.Stopwatch]::StartNew()
    do {
        $adapter = Get-WifiAdapters | Where-Object Name -EQ $Name
        if ($adapter.State -eq 'connected' -and $adapter.SSID -ceq $Ssid) { return }
        Start-Sleep -Milliseconds 500
    } while ($timer.Elapsed.TotalSeconds -lt $TimeoutSeconds)

    throw "Timed out connecting to Wi-Fi '$Ssid' after $TimeoutSeconds seconds."
}

function Test-RobotAdb {
    $ErrorActionPreference = 'Continue'
    $state = & $adb -s $RobotAddress get-state 2>$null
    $LASTEXITCODE -eq 0 -and ($state -join '').Trim() -eq 'device'
}

function Connect-RobotAdb {
    $ErrorActionPreference = 'Continue'
    Write-Host "Connecting ADB to $RobotAddress..."
    $timer = [Diagnostics.Stopwatch]::StartNew()
    do {
        $result = & $adb connect $RobotAddress 2>&1
        if (Test-RobotAdb) { return }
        Start-Sleep -Milliseconds 500
    } while ($timer.Elapsed.TotalSeconds -lt $TimeoutSeconds)

    throw "ADB could not reach a ready device at $RobotAddress. $($result -join ' ')"
}

$exitCode = 0
$previousSerial = $env:ANDROID_SERIAL
$restoreWifi = $false
$disconnectAdb = $false
$locked = $false
$mutex = [Threading.Mutex]::new($false, 'Local\FTCBioBuzzDeploy')
Push-Location -LiteralPath $PSScriptRoot
try {
    try { $locked = $mutex.WaitOne(0) }
    catch [Threading.AbandonedMutexException] { $locked = $true }
    if (!$locked) { throw 'Another FTCBioBuzz deployment is already running.' }

    $adb = Find-Adb
    $buildTask = ':TeamCode:assembleSloth'
    $deployArgs = @(':TeamCode:deploySloth', '-x', $buildTask)
    if ($Full) {
        $buildTask = ':TeamCode:assembleDebug'
        $deployArgs = @(':TeamCode:installDebug')
    }

    & .\gradlew.bat $buildTask --console=plain
    if ($LASTEXITCODE -ne 0) {
        $exitCode = $LASTEXITCODE
        throw 'The build failed. Deployment stopped.'
    }

    if (!$SkipWifi) {
        $adapters = @(Get-WifiAdapters)
        $previousWifi = if ($WifiInterface) {
            $adapters | Where-Object Name -EQ $WifiInterface
        } else {
            $onRobotWifi = $adapters | Where-Object { $_.State -eq 'connected' -and $_.SSID -ceq $RobotSsid } | Select-Object -First 1
            if ($onRobotWifi) { $onRobotWifi }
            elseif ($adapters.Count -eq 1) { $adapters[0] }
        }
        if (!$previousWifi) { throw 'Select a Wi-Fi adapter with -WifiInterface or connect manually and use -SkipWifi.' }
        if ($previousWifi.State -notin @('connected', 'disconnected')) {
            throw "Windows did not report a recognized state for '$($previousWifi.Name)'. Connect manually and use -SkipWifi."
        }

        if ($previousWifi.State -ne 'connected' -or $previousWifi.SSID -cne $RobotSsid) {
            if ($previousWifi.State -eq 'connected' -and (!$previousWifi.Profile -or !$previousWifi.SSID)) {
                throw 'Windows did not report the previous Wi-Fi profile and SSID. Connect manually and use -SkipWifi.'
            }
            $restoreWifi = $true
            Connect-Wifi $previousWifi.Name $WifiProfile $RobotSsid
        }
    }

    if (!(Test-RobotAdb)) {
        $disconnectAdb = $true
        Connect-RobotAdb
    }

    $env:ANDROID_SERIAL = $RobotAddress
    Write-Host "Deploying to $RobotAddress..."
    & .\gradlew.bat @deployArgs --offline --console=plain
    if ($LASTEXITCODE -ne 0) {
        $exitCode = $LASTEXITCODE
        throw 'Deployment failed. See the Gradle output above.'
    }
} catch {
    if ($exitCode -eq 0) { $exitCode = 1 }
    [Console]::Error.WriteLine($_.Exception.Message)
} finally {
    $env:ANDROID_SERIAL = $previousSerial
    try {
        if ($disconnectAdb) {
            & $adb disconnect $RobotAddress
            if ($LASTEXITCODE -ne 0) { throw "Could not disconnect ADB from $RobotAddress." }
        }
    } catch {
        if ($exitCode -eq 0) { $exitCode = 1 }
        Write-Warning $_.Exception.Message
    }

    try {
        if ($restoreWifi) {
            if ($previousWifi.State -eq 'connected') {
                Connect-Wifi $previousWifi.Name $previousWifi.Profile $previousWifi.SSID
            } else {
                & netsh.exe wlan disconnect "interface=$($previousWifi.Name)"
                if ($LASTEXITCODE -ne 0) { throw "Could not disconnect Wi-Fi adapter '$($previousWifi.Name)'." }
            }
        }
    } catch {
        if ($exitCode -eq 0) { $exitCode = 1 }
        Write-Warning $_.Exception.Message
    }

    Pop-Location
    if ($locked) { $mutex.ReleaseMutex() }
    $mutex.Dispose()
}

if ($exitCode -eq 0) {
    if ($Full) {
        Write-Host "Robot Controller APK installed on $RobotAddress. Start the app before hot reloading."
    } else {
        Write-Host "Sloth upload complete on $RobotAddress. Check for the 'Processed Sloth Load' notification on the controller."
    }
}
exit $exitCode
