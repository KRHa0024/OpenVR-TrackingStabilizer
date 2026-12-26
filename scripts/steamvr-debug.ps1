<#
.SYNOPSIS
  Runs the freshly built driver in a separate SteamVR with virtual devices and checks what comes out.
.DESCRIPTION
  Starts SteamVR's own vrserver with its configuration, logs and driver list in build\steamvr-debug, so the
  everyday SteamVR settings and registered drivers are neither read nor changed. Two drivers are
  loaded: build\package\trackingstabilizer and the virtual headset, controllers and trackers of
  tools\ots-testdriver, which walk around and get lost, jump or fly away on a fixed script.
  ots-vrcheck then reads the devices as a game would and compares them with the true positions.

  No headset is needed. The everyday SteamVR must be closed. Only processes started here are stopped.
.EXAMPLE
  .\scripts\steamvr-debug.ps1             # run the check (about 45 s), exit code 0 = all within limits
  .\scripts\steamvr-debug.ps1 -NoFilter   # the same with the correction off, to see the raw faults
  .\scripts\steamvr-debug.ps1 -Window     # also start the compositor and the app; runs until Enter
#>
param([switch]$Window, [switch]$NoFilter, [switch]$NoFaults, [int]$Seconds = 0)
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$build = Join-Path $repo 'build'
$work = Join-Path $build 'steamvr-debug'
$cli = Join-Path $build 'tools\ots-cli\Release\ots-cli.exe'
$check = Join-Path $build 'tools\ots-testdriver\Release\ots-vrcheck.exe'
$overlay = Join-Path $build 'tools\ots-overlay\Release\ots-overlay.exe'
$drivers = (Join-Path $build 'package\trackingstabilizer'), (Join-Path $build 'package-test\ots_test')
foreach ($need in @($cli, $check, $overlay) + $drivers) { if (-not (Test-Path $need)) { throw "Build the Release configuration first. Missing: $need" } }

$names = 'vrserver', 'vrmonitor', 'vrcompositor', 'vrdashboard', 'vrstartup', 'vrwebhelper'
if (Get-Process -Name $names -ErrorAction SilentlyContinue) { throw 'SteamVR is running. Close it first.' }

# Only the location of SteamVR comes from the everyday configuration.
$real = Get-Content (Join-Path $env:LOCALAPPDATA 'openvr\openvrpaths.vrpath') -Raw -Encoding UTF8 | ConvertFrom-Json
$bin = Join-Path $real.runtime[0] 'bin\win64'

$config = Join-Path $work 'config'
$logs = Join-Path $work 'logs'
foreach ($d in $config, $logs) { if (Test-Path $d) { Remove-Item -Recurse -Force $d }; New-Item -ItemType Directory -Force $d | Out-Null }
$utf8 = New-Object System.Text.UTF8Encoding $false
$paths = @{ version = 1; jsonid = 'vrpathreg'; runtime = @($real.runtime[0]); config = @($config); log = @($logs); external_drivers = $drivers }
$pathFile = Join-Path $work 'openvrpaths.vrpath'
[IO.File]::WriteAllText($pathFile, ($paths | ConvertTo-Json), $utf8)
$settings = [ordered]@{
    steamvr = @{ activateMultipleDrivers = $true; forcedDriver = 'ots_test'; requireHmd = $true; enableHomeApp = $false; startMonitorFromAppLaunch = $false
                 mirrorViewVisibility = 0; showMirrorView = $false; startDashboardFromAppLaunch = $true; pauseCompositorOnStandby = $false }
    power = @{ turnOffScreensTimeout = 86400; turnOffControllersTimeout = 0; pauseCompositorOnStandby = $false }
    driver_lighthouse = @{ enable = $false } # leaves the real devices and base stations alone
    driver_trackingstabilizer = @{ filterEnabled = -not $NoFilter; handEnabled = $true; bodyEnabled = $true; outlierEnabled = $true; recordDir = (Join-Path $work 'sessions') }
}
[IO.File]::WriteAllText((Join-Path $config 'steamvr.vrsettings'), ($settings | ConvertTo-Json -Depth 5), $utf8)

# Windows PowerShell turns a native program's stderr into an error; with 'Stop' that would end the script.
function Get-Devices { $ErrorActionPreference = 'Continue'; "$(& $cli devices 2>$null)" }

$saved = @{}
$variables = @{ VR_PATHREG_OVERRIDE = $pathFile; VR_CONFIG_PATH = $config; VR_LOG_PATH = $logs; OTS_PIPE = 'OpenVR-TrackingStabilizer-Debug'
                OTS_TEST_FAULTS = $(if ($NoFaults) { '0' } else { '1' }); LOCALAPPDATA = $env:LOCALAPPDATA
                OTS_FRAME_STATS = (Join-Path $work 'frames.txt') } # frame rate of the app, one line a second
if ($Window) { $variables.LOCALAPPDATA = Join-Path $work 'appdata' } # the app's own settings
foreach ($k in $variables.Keys) { $saved[$k] = [Environment]::GetEnvironmentVariable($k); [Environment]::SetEnvironmentVariable($k, $variables[$k]) }

$started = @()
$since = Get-Date
$code = 1
try {
    $server = Start-Process (Join-Path $bin 'vrserver.exe') -ArgumentList '--keepalive' -PassThru -WindowStyle Hidden
    $started += $server
    $ready = $false
    for ($i = 0; $i -lt 60 -and -not $ready; $i++) {
        Start-Sleep -Milliseconds 500
        if ($server.HasExited) { throw "vrserver exited with code $($server.ExitCode). See $logs" }
        $ready = (Get-Devices) -match 'LHR-7E570006'
    }
    if (-not $ready) { throw "The driver did not come up in 30 s. See $logs" }
    Write-Host "SteamVR (process $($server.Id)) is up with the virtual devices. Logs: $logs"
    if ($Window) {
        $started += Start-Process (Join-Path $bin 'vrcompositor.exe') -PassThru
        Start-Sleep 4
        $started += Start-Process $overlay -PassThru
        if ($Seconds) { Start-Sleep $Seconds } else { Read-Host 'Press Enter to stop' | Out-Null }
        $code = 0
    } else {
        $ErrorActionPreference = 'Continue'
        $csv = Join-Path $work 'positions.csv' # cycle time, device, valid, output x y z, true x y z
        if ($NoFaults) { & $check --csv $csv --no-faults } else { & $check --csv $csv }
        $code = $LASTEXITCODE
        & $cli log 0 | Set-Content (Join-Path $work 'driver-log.json') -Encoding UTF8
    }
} finally {
    # The processes started here, and the helpers SteamVR started from them.
    $all = Get-CimInstance Win32_Process
    $ids = @($started | ForEach-Object Id)
    for ($more = $true; $more; ) {
        $children = @($all | Where-Object { $ids -contains $_.ParentProcessId -and $ids -notcontains $_.ProcessId -and $_.CreationDate -ge $since } | ForEach-Object ProcessId)
        $ids += $children
        $more = $children.Count -gt 0
    }
    foreach ($id in $ids) { Stop-Process -Id $id -Force -ErrorAction SilentlyContinue }
    foreach ($k in $saved.Keys) { [Environment]::SetEnvironmentVariable($k, $saved[$k]) }
}
exit $code
