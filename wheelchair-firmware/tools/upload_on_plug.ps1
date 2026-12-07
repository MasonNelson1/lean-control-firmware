# Upload the current build whenever the Teensy is plugged in over USB (Windows).
#   tools\upload_on_plug.ps1           one upload, then exit
#   tools\upload_on_plug.ps1 -Watch    keep going: every plug-in gets the latest build
# PowerShell port of upload_on_plug.sh. Uploads only if the build differs from
# the last one uploaded here. After an upload the chair chases its 4 mode LEDs
# 3 times on boot (new-firmware signal), and its DBG BOOT line (stamp=) matches
# the stamp printed here.
param([switch]$Watch, [double]$TimeoutMinutes = 120)
$ErrorActionPreference = 'Stop'
Set-Location (Join-Path $PSScriptRoot '..')
$marker = '.pio\last-uploaded.sha256'
$hex = '.pio\build\teensy41\firmware.hex'

function Test-Plugged {
    [bool](Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue |
        Where-Object { $_.InstanceId -match 'VID_16C0' })
}
function Get-Stamp {
    $line = Select-String -Path 'src\build_stamp.h' -Pattern 'BUILD_STAMP 0x([0-9a-f]+)' -ErrorAction SilentlyContinue
    if ($line) { $line.Matches[0].Groups[1].Value }
}
function Say($msg) { Write-Host "$(Get-Date -Format HH:mm:ss) $msg" }
function Invoke-Upload {
    # pio run -t upload with a 180 s limit; true if PlatformIO reports SUCCESS.
    $log = New-TemporaryFile
    $p = Start-Process pio -ArgumentList 'run', '-t', 'upload' -NoNewWindow -PassThru `
        -RedirectStandardOutput $log -RedirectStandardError "$log.err"
    if (-not $p.WaitForExit(180000)) { $p.Kill(); return $false }
    $ok = (Get-Content $log -Tail 3) -match 'SUCCESS'
    Remove-Item $log, "$log.err" -ErrorAction SilentlyContinue
    [bool]$ok
}

$deadline = (Get-Date).AddMinutes($TimeoutMinutes)
while ((Get-Date) -lt $deadline) {
    if (-not (Test-Plugged)) { Start-Sleep 3; continue }
    pio run *> $null
    if ($LASTEXITCODE -ne 0) { Say 'build failed; fix it before uploading'; exit 1 }
    $want = (Get-FileHash $hex -Algorithm SHA256).Hash.ToLower()
    if ((Test-Path $marker) -and ((Get-Content $marker -Raw).Trim() -eq $want)) {
        Say "Teensy plugged in; already has this build (stamp $(Get-Stamp))"
    } else {
        Say "Teensy plugged in; uploading build stamp $(Get-Stamp)"
        $ok = $false
        foreach ($attempt in 1..3) {  # the first try can land while Windows is still enumerating it
            Start-Sleep 2
            if (Invoke-Upload) { $ok = $true; break }
            Say "upload attempt $attempt failed"
        }
        if ($ok) {
            Set-Content -Path $marker -Value $want -NoNewline
            Say "UPLOAD OK: stamp $(Get-Stamp). The chair's 4 mode LEDs chase 3 times as it boots."
            if (-not $Watch) { exit 0 }
        } else {
            Say 'UPLOAD FAILED after 3 tries'
            if (-not $Watch) { exit 2 }
        }
    }
    if (-not $Watch) { exit 0 }
    while (Test-Plugged) { Start-Sleep 3 }   # wait for the unplug before watching again
    Say 'unplugged; watching for the next plug-in'
}
