# The booth's own Brave window: a dedicated profile with a debug port (9334), so the agent can see and
# screenshot exactly what the booth screen shows (tools\pitwall\booth_shot.cjs). Like the finances browser.
$prof = "$env:USERPROFILE\.config\lean-booth\browser-profile"
New-Item -ItemType Directory -Force $prof | Out-Null
$brave = "C:\Program Files\BraveSoftware\Brave-Browser\Application\brave.exe"
$cmd = "`"$brave`" --remote-debugging-port=9334 --user-data-dir=`"$prof`" --no-first-run --no-default-browser-check " +
       "--autoplay-policy=no-user-gesture-required --new-window http://127.0.0.1:7788/booth"
Invoke-CimMethod -ClassName Win32_Process -MethodName Create -Arguments @{CommandLine = $cmd } | Out-Null
Write-Output "Booth Brave started (debug port 9334): http://127.0.0.1:7788/booth  -- press F11 for full screen"

# Middle mouse button anywhere = STOP to the chair (stop_hotkey.py; one copy only, it checks itself).
# The real interpreter, not the WindowsApps alias (WMI cannot start the alias).
$pyw = (python -c "import sys; print(sys.executable)") -replace 'python\.exe$', 'pythonw.exe'
$hk = "`"$pyw`" `"$PSScriptRoot\stop_hotkey.py`""
Invoke-CimMethod -ClassName Win32_Process -MethodName Create -Arguments @{CommandLine = $hk } | Out-Null
Write-Output "Middle-click STOP armed everywhere (one high beep = delivered, two low beeps = NOT delivered)"
