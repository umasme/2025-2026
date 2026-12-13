# Antigravity task · Verify the Lunabotics Windows x64 build

Verify the **debug application, release ZIP and Phase 2 feedback loop** on a Windows x64 desktop. Work in the local checkout containing `Rover\Simulator\windows.ps1`. Report what you actually ran. Mark any unavailable checks BLOCKED and include the missing prerequisite.

## Boundaries

- Preserve local work. Record the current commit and working tree before testing. Do not edit, regenerate or format `Rover\UMRS\src\main.rs` or `Rover\UMRS\src\planner.rs`. Do not change expected hashes or thresholds to make a test pass.
- Use only the simulator's Cargo project under `Rover\Simulator\adapter`. Never launch the production UMRS binary or connect to CAN hardware. The simulator uses a local Rust executable and Python pipes. It requires no WSL, ROS, physical CAN interface or ZeroMQ service.
- Verify first. Keep logs, screenshots and exports outside tracked source. Report failures with reproduction steps. Leave commits, pushes and repairs for the owner.

## 1. Check the checkout and prerequisites

Start PowerShell in the repository root. These commands assume a single PowerShell session. Use an ordinary writable checkout, with several GB free for caches and recordings.

```powershell
$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path .).Path
$sim = Join-Path $repo 'Rover\Simulator'
$evidence = Join-Path $env:TEMP ("Lunabotics verification " + (Get-Date -Format 'yyyyMMdd-HHmmss'))
New-Item -ItemType Directory -Path $evidence | Out-Null
$protected = @("$repo\Rover\UMRS\src\main.rs", "$repo\Rover\UMRS\src\planner.rs")
$before = Get-FileHash -Algorithm SHA256 -LiteralPath $protected
$before | Export-Csv "$evidence\before.csv" -NoTypeInformation
git rev-parse HEAD
git status --short
Get-Command flutter, py, cargo, rustc
flutter --version
flutter doctor -v
py -3.12 -c "import platform, sys; print(sys.version, platform.machine(), sys.maxsize > 2**32)"
rustc -vV
cargo --version
Set-Location $sim
```

Check for Flutter with Dart 3.8 or newer, Visual Studio 2022 with Desktop development with C++, CMake and a Windows SDK, x64 Python 3.12, and Rust stable 1.85+ with host `x86_64-pc-windows-msvc`. Flutter 3.32.8 and Rust 1.94 were used in the Linux checks. Record the actual Windows versions. The first build needs access to pip, Cargo and Flutter packages. Follow local policy for missing tools. Keep certificate and execution policy settings intact.

## 2. Run automated checks and the debug GUI

```powershell
.\windows.ps1 test
.\windows.ps1 run
```

Run the commands separately. Record the output of each in the evidence folder. Stop the affected stage on a nonzero exit or exception. The test command builds the simulator adapter and runs its planner test, Python tests, Flutter analysis and Flutter tests. The initial baseline is 1 Rust, 18 Python and 2 Flutter tests, no skips and clean analysis. Confirm that the integrity check actually ran.

In the debug window check the following items.

1. Confirm **PYTHON • READY** with **Full cycle** selected and a stationary rover. Check labels, units and toolbar at 100% and 125% Windows scaling where available. Resize the window and scroll the telemetry pane. Capture a screenshot.
2. Select **10×** and start. Pause, wait three seconds and confirm the tick is unchanged. Single-step once and confirm exactly one additional tick. Resume and let the run finish. Check the baseline in section 4. Export JSON before resetting. Record the absolute path in the notification.
3. Reset, select **Manual** and start. Check W/S forward and reverse, A/D steering, Q excavation and E belt operation after retraction. Check key release and focus loss. Switching away should pause Manual. Resume and press Space to stop. Test the power icon and confirm a fresh ready session.
4. Edit the arena. Place, drag, resize and delete a boulder and a crater. Verify that a reserved-zone placement is rejected on Apply. Cancel, generate the same seed twice using **#** and confirm repeatability. Restore the default arena before baseline checks.
5. Close the window and end the debug session. Check that its Python and Rust children exit. Do not stop unrelated processes.

## 3. Build, extract and test the release

```powershell
Set-Location $sim
$started = Get-Date
.\windows.ps1 package
$archive = Get-ChildItem .\dist\Lunabotics-*.zip |
    Where-Object { $_.LastWriteTime -ge $started } |
    Sort-Object LastWriteTime -Descending | Select-Object -First 1
if (-not $archive) { throw 'No new release ZIP produced' }
Get-FileHash -Algorithm SHA256 -LiteralPath $archive.FullName
$app = Join-Path $evidence 'Extracted Windows build'
Expand-Archive -LiteralPath $archive.FullName -DestinationPath $app
foreach ($part in 'lunar_sim.exe','flutter_windows.dll','data\app.so','backend\RoverSimulationEngine.exe','backend\umrs-sim.exe','backend\_internal') {
    if (-not (Test-Path -LiteralPath (Join-Path $app $part))) { throw "Missing $part" }
}
Set-Location $evidence
py -3.12 "$sim\examples\check_worker.py" "$app\backend\RoverSimulationEngine.exe"
if ($LASTEXITCODE -ne 0) { throw 'Extracted worker verification failed' }
$gui = Start-Process -FilePath "$app\lunar_sim.exe" -WorkingDirectory $evidence -PassThru
$gui.Id
```

The package command repeats the tests, builds the x64 Flutter runner, bundles Python with PyInstaller, copies the Rust adapter, and checks both workers before creating the archive. Test the extracted copy with spaces in its path. The independent worker checker drives the actual protocol and verifies the turn export and the beginning of A* navigation. Python here runs the checker. The release itself must use the two executables inside its own `backend` directory.

While an autonomous run is active, inspect the process tree. Confirm that `lunar_sim.exe` owns the packaged engine and that the engine runs the packaged `umrs-sim.exe`. Use Task Manager or the following command. Record only the relevant process IDs and paths.

```powershell
Get-CimInstance Win32_Process |
    Where-Object { $_.ExecutablePath -like "$app\*" } |
    Select-Object Name, ProcessId, ParentProcessId, ExecutablePath
```

Where available, repeat the launch on a clean Windows x64 desktop with the VC++ runtime and no developer SDKs. Record this separately. A development machine alone cannot prove clean-machine compatibility.

## 4. Verify the extracted GUI and exported data

Use the restored default arena for each run. Choose the scenario, select 10× and start. Record the run result and export before changing scenarios.

| Scenario | Expected evidence |
| --- | --- |
| Full cycle | PASS, 14,400 ticks in 144 simulated seconds, 96,480 CAN frames, 4,320 camera samples, 8.76 m, 20 L in target, 0 contacts. Repeat at a different speed with a pause and compare trace hashes on the same machine. |
| UMRS turn | Rust enters TestTurn and returns to Manual. PASS near tick 2,197 with final yaw about 171.4° from an initial 90°. The controller accepts a turn within 0.15 rad of its goal. |
| UMRS excavate | TestExcavate drives M5, actuator and belt. PASS near tick 2,233 with about 7.66 L collected and tool retracted. |
| UMRS mission | Observe the blue estimate ring and position error. Expect Excavate, AutoTurn around 5.28 s and AutoDrive around 48.72 s of simulated time. Pause, step, resume and inspect the recorded timeline. Stop early for INCOMPLETE, or let it reach the 90,000-tick limit for the full diagnostic. |

The reference mission ran for 900 simulated seconds, entered A* navigation and timed out with **FAIL**. It alternated turns and short drives. Preset 1 starts its estimate at (0.50, 0.50) m while the simulated rover starts at (1.00, 0.90) m. The preset targets (6.80, 2.57) m while the 2027 berm is at (5.38, 0.90) m. The production mission uses timed excavation and dumping placeholders. Preserve these differences. Report **Windows integration** and **mission behavior** separately. Missing feedback, a frozen GUI, crashes or inability to reach navigation are integration failures.

Record the notification path for each GUI export and distinguish those files from the earlier worker check. With the specified release working directory, files should appear under `$evidence\sim_test`. The scripted full cycle takes about 41 MB. A full mission can exceed 300 MB and the checker loads it into memory.

```powershell
Get-ChildItem "$evidence\sim_test\*.json" | Select-Object Name, Length
$recordings = Get-ChildItem "$evidence\sim_test\*.json"
foreach ($recording in $recordings) {
    py -3.12 "$sim\examples\validate.py" $recording.FullName
    Write-Output "$($recording.Name) checker exit code $LASTEXITCODE"
}
```

The checker should print **Verified**, the outcome, counts and trace hash. It exits zero for PASS and nonzero for FAIL, INCOMPLETE or MANUAL. An **Invalid recording** message or a traceback indicates a separate export or checker failure. In the mission JSON inspect `metadata.input_source` for UMRS, `summary.controller.transitions`, the feedback and perception counts, `summary.checks["A* navigation"]` and the end reason.

Close the app during an active UMRS run as a separate shutdown check. Wait five seconds. Repeat the process query and confirm no children from that build remain.

## 5. Check integrity and return a report

```powershell
Set-Location $repo
$after = Get-FileHash -Algorithm SHA256 -LiteralPath $protected
$after | Export-Csv "$evidence\after.csv" -NoTypeInformation
if (Compare-Object $before $after -Property Path,Hash) { throw 'Protected source changed' }
git status --short
Write-Output $evidence
```

Write `WINDOWS_VERIFICATION_REPORT.md` in the evidence folder. Include the commit, Windows version, architecture, tool versions, test counts, ZIP SHA-256 and absolute artifact paths. Give each stage a PASS, FAIL or BLOCKED verdict with evidence. Include screenshots, JSON paths, trace hashes, the first failing command and its error text, shutdown observations and protected-file comparison. Clearly identify the full-mission result even if the build passes. Do not publish the report or change the rover code.
