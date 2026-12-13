# Lunabotics rover simulator

Phase 1 runs the rover in a deterministic 2D arena. The Flutter Windows app starts a local Python process for physics, CAN messages, sensor generation and recording. No rover hardware, ROS, CAN adapter or network service is needed. The default **Full cycle** remains scripted. Select **UMRS mission**, **UMRS turn** or **UMRS excavate** to use the original Rust decision logic with simulated inputs and outputs. See [the Windows verification task for Antigravity](ANTIGRAVITY_WINDOWS_VERIFICATION.md).

## Run on Windows x64

Install the following development tools.

- Flutter with Dart 3.8 or later. The tested SDK is Flutter 3.32.8. Put `flutter` on PATH.
- Visual Studio 2022 with **Desktop development with C++**, CMake and the Windows SDK. Check the Windows toolchain with `flutter doctor -v`.
- Stable Rust 1.85+ and Cargo with the x64 MSVC toolchain. Keep the repository layout so the adapter can read the two original files in `../UMRS/src`.
- 64-bit Python 3.12 with the Windows Python launcher. Check that `py -3.12 --version` works.

Open PowerShell in the folder containing `windows.ps1` (`Rover\Simulator` in the repository). Run one of these commands.

```powershell
.\windows.ps1 run
.\windows.ps1 test
.\windows.ps1 package
```

**Run** creates a project-local virtual environment, installs the Python and Flutter dependencies, builds the Rust adapter if Cargo is available and starts the Windows app in debug mode. Wait for **PYTHON • READY**, select **Full cycle** and press **Start**. Choose **10×** for a quick check. The default run takes 144 simulated seconds. The result appears below the map. Scroll the telemetry pane to see individual checks and CAN traffic.

**Test** builds the Rust adapter, tests the planner and runs the Python suite, Flutter analysis and Flutter tests, including a real subprocess and GUI interaction. The same test command works on Linux with PowerShell 7, Rust, Flutter and Python 3.12. The repository test checks hashes of the protected Rust files, with CRLF normalized.

**Package** runs the tests, builds the Windows x64 release, bundles a Python engine using PyInstaller alongside `umrs-sim.exe`, tests the pair and creates `dist\Lunabotics-<timestamp>.zip`. Extract the whole archive to a writable directory and launch `lunar_sim.exe`. Keep `backend`, `data` and the DLLs alongside the app. A packaged build needs the Microsoft Visual C++ x64 runtime. The packaged app runs without installing Flutter, Python or Rust on the target computer.

### Alternative development launch

If your system restricts PowerShell scripts, use a terminal in the simulator directory.

```powershell
cargo build --manifest-path adapter/Cargo.toml --target-dir adapter/target --release --locked
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r backend\requirements.txt
$env:LUNA_PYTHON = (Resolve-Path .\.venv\Scripts\python.exe).Path
$env:LUNA_BACKEND = (Resolve-Path .\backend\server.py).Path
Set-Location frontend
flutter pub get
flutter run -d windows
```

## Drive, inspect and edit

| Control | Behavior |
| --- | --- |
| Scenario menu | Full cycle, Straight line, Rotation, Stationary, Manual or one of the three UMRS scenarios. Changing scenario resets the recording. |
| Start, Pause, Resume | Advance or freeze simulation time. Python stays available while paused. |
| Single tick | Advance 10 ms from ready or paused. |
| Stop or Space | End the current run and preserve its trace for inspection. Reset to run again. |
| Speed | 0.1×, 0.25×, 0.5×, 1×, 2×, 5× or 10×. Pacing changes never skip physics steps. |
| Manual | Start, then hold W/S for forward/reverse and A/D to turn. Hold Q to lower and excavate. Release Q to retract. Hold E to unload with the tool retracted. Q and E together neutralize commands. Losing focus pauses manual mode. |
| Map | Zoom and pan. Toggle the grid, perceived points and path, or fit the whole arena. |
| Edit arena | Pauses the run. Choose Boulder or Crater and click to place. Drag an object, use its diameter slider, or remove it with Delete. Apply & reset validates the draft. Cancel keeps the existing run. |
| Randomize, #, restore | Generate a six-object layout with the next seed, enter a seed or restore the original fixture. The fixed default fixture is separate from random layouts. |
| Timeline | Pause or stop and drag to inspect a recorded tick. Resume continues at the live end of the trace. |
| Power icon | Restart the Python process. Closing the window requests a clean shutdown. |

**Export before changing a layout, resetting or restarting.** These operations discard the in-memory session and temporary trace. Edited layouts can deliberately violate the minimum obstacle count for experiments. The validation result flags that condition.

## Validation

Click **Export validation JSON** once there is at least one tick. The app shows the full output path. The worker creates `sim_test/` in its current working directory, inherited from the GUI. In a typical development launch this is `frontend/sim_test/`. An export during a run captures the prefix through the current tick. Output is written to a temporary file and renamed on success.

The filename follows `simulation_<scenario>_seed-<seed>_<UTC timestamp>_<run id prefix>.json`. Allow about 41 MB per full cycle plus the temporary trace. The recorder spools rows to disk. The example checker loads the entire JSON document into memory.

With Python dependencies installed, run a full cycle without the GUI or check an existing recording. The second command uses only the Python standard library.

```powershell
.\.venv\Scripts\python.exe examples\validate.py
py -3.12 examples\validate.py .\sim_test\<recording>.json
```

The checker verifies the clock, frame order, payload lengths, counts, final pose, material and trace hash. Its exit code is zero for a verified PASS. Each JSON document contains the following sections.

| Section | Fields and units |
| --- | --- |
| `metadata` | Schema version 1, scene, exact obstacle list, rover parameters, sensor profile, assumptions and timebase |
| `initial_state` | Tick zero pose, sensor state and material |
| `input_schedule` | Script segments with exclusive end ticks, phase labels and raw device commands. Manual runs record applied commands in each row. UMRS runs have an empty schedule and include the controller response in each row. |
| `trace` | Every 10 ms, including tick, time in microseconds, phase, inputs, pose, speed, sensors, fresh camera flag, CAN frames, contacts, terrain patch, material and events |
| `summary` | PASS, FAIL, INCOMPLETE or MANUAL, individual checks, distance, duration, final pose, volume balance, contact events, counts and SHA-256 |

The hash covers every trace row encoded as compact JSON with sorted keys and a trailing LF. Run IDs, filenames, wall time and UI pacing are excluded. Repeated inputs on the same runtime should produce the same hash. The export preserves both command frames at the beginning of a tick interval and feedback at the end. Each frame carries its own timestamp, sequence, direction, extended ID, DLC, hex payload and decoded values.

### Baseline checks

The default script initializes, lowers to 12 cm, cuts, retracts, drives along +X, deposits, reverses and settles. It starts at (1.00, 0.90) m, yaw 90°. The unobstructed lane is intentional. Randomized or edited arenas can obstruct this fixed script.

| Expected measurement | Full cycle |
| --- | ---: |
| Simulated time / ticks | 144 s / 14,400 |
| Approach X at tick 7,300 | 5.38 m |
| Distance | 8.76 m |
| Scored target / remaining payload | 20 L / 0 L |
| CAN frames / camera samples | 96,480 / 4,320 |
| Contacts | 0 |

The engine checks return pose within 1 mm and 0.001 rad, approach within 1 mm, target volume within 0.001 L, ADC, independent terrain and payload balances within 1e-7 L, sensor cadence, violations and object counts. The short scripts separately check stationary drift, straight-line distance and turn angle. Passing validates the ideal model against these criteria. Hardware calibration and competition scoring still require measurements.

## Arena and model limits

The reference is the supplied **NASA Lunabotics Challenge Guidebook 2026–2027**, §§11.1–11.4 and Figure 9 on printed page 27. The lower-left starting corner is the origin. X points right and the guidebook's second horizontal coordinate is called Z in UMRS. Yaw increases clockwise from +Z, in radians except where marked degrees.

- Figure 9 gives 6.88 × 5.00 m, with excavation ending at X = 2.50 m. Section 11.2 describes approximately 6.8 × 5.0 m **between ducts**. The model uses the drawing's rectangle and a 0.17 m interior margin for the ducts. This choice needs survey confirmation.
- The wall-referenced 2.20 × 0.90 m scoring box is centered at (5.38, 0.90) m. Only positive terrain change within X = 4.28–6.48 and Z = 0.45–1.35 m counts.
- Provisional dimensions inferred from the drawing include the 2 × 2 m starting zone, construction zone at X = 3.88–6.88 and Z = 0–1.50 m, and 0.50 m square column centered at (3.60, 2.65) m. Marker location (0, 0.90) m and default obstacle positions are simulator fixtures.
- Boulders have 30–40 cm diameters. The editor uses 40–50 cm craters with 20 cm parabolic depth. At least three of each are included. Overlaps, the start, column, berm and perimeter are reserved.
- The differential-drive model uses the coordinator's 0.13335 m wheel radius, 1.06625 m track and 64:1 reduction. It applies ideal traction, instantaneous motor response, an estimated chassis footprint and oriented contact tests. Wheel heights determine pitch and roll. The nominal 45 cm soil bed uses a 1 cm grid. A patch stores its lower-left cell, size in cells and signed height change in metres.
- Tool offsets, 42 cm square transfer area, 20 L capacity, actuator and belt rates, camera placement, fields of view and sensor timing assumptions require calibration. The simulation omits granular flow, motor dynamics, sensor noise and raw camera images. Contact penalties are diagnostic.

## Process and rover interfaces

Flutter renders snapshots with a 2D CustomPainter and uses private stdin/stdout pipes to a single local worker. `backend/server.py` handles newline-delimited JSON with protocol version 1. Requests carry `cmd` and a request number. Responses include `ready`, `ack`, `snapshot` and `error`. The worker owns the 100 Hz clock and sends live updates around 30 Hz. The full trace is independent of the dashboard refresh rate.

`backend/bus.py` builds and decodes extended, little-endian classic CAN messages in memory with python-can. The contract follows `../UMRS/src/main.rs` and `../Tools/new_can.ino`. The script issues commands at 50 Hz and models the one-second auxiliary watchdog.

| Extended ID | Payload | Cadence |
| --- | --- | ---: |
| `02050481–02050485` | Five individual float32 RPM commands, three zero bytes, 01 | 50 Hz |
| `00100001` | Signed int16 actuator and belt commands, four zero bytes | 50 Hz |
| `02052C80` | Eight FF bytes | 50 Hz |
| `02051841–02051845` | Five individual float32 RPM reports, four zero bytes | 50 Hz |
| `02051881` | Float32 M1 position in assumed motor turns, four zero bytes | 50 Hz |
| `00200001` | uint16 actuator ADC and float32 belt position in cm | 10 Hz |
| `00200002` | Signed int16 yaw, pitch and roll in hundredths of a degree | 10 Hz |

`backend/world.py` produces the processed perception structure consumed by UMRS. It follows `../Drivers/perception.py` for 16 front bands, 0.4–3.0 m depth, confirmation in three of five samples and camera-relative point detections. Rocks, column and ducts return positive detections. Craters affect wheel height. The rear marker yields `ARUCO_LOCKED` and four values (right, vertical, forward, ideal corrected yaw) or `BLIND (ENC)` and an empty array. VO fields are idle and the optional yaw rate defaults to zero.

## Phase 2 · Closed-loop UMRS

Select a UMRS scenario in the same dropdown. Start, pause, step, replay, change speed and export work through the existing controls. The orange rover shows ground truth. The blue ring and heading show the coordinator estimate. The line between them represents horizontal position error. On the mission screen the blue point marks the original UMRS goal.

| Scenario | Controller input | End condition |
| --- | --- | --- |
| UMRS mission | G and preset 1 | MissionComplete, a controller halt, first contact or 900 s |
| UMRS turn | 1 for a right turn | Return to Manual, first contact or 60 s |
| UMRS excavate | 7 for a tool test | Return to Manual, first contact or 180 s |

**The controller under test is unchanged.** `adapter/src/main.rs` uses Rust's `include!` on `../UMRS/src/main.rs`. The original `mod planner` resolves the adjacent `planner.rs`. The simulator crate builds separately. Its only external dependencies are Serde and serde_json. Do not run the production Cargo project to start a simulation.

### Data flow

1. Python starts the local `umrs-sim` child on the first autonomous tick. The simulator crate substitutes only the external interfaces used by UMRS, including time, terminal I/O, SocketCAN and ZeroMQ. No physical or TCP socket opens. The normal production binary and transport drivers are outside this test's coverage.
2. Python sends the last interval's raw feedback bytes and any newly sampled perception JSON once per 20 ms via private pipes. The adapter exposes those messages to the original receive loops. The worker waits for initial feedback before delivering the scenario key at 200 ms. The original 300 × 300 occupancy grid at 5 cm resolution feeds the original A* planner.
3. Rust emits the coordinator's five motor frames, auxiliary command and heartbeat. Python validates the complete batch before applying it. Every other 10 ms physics step holds the last command. The published position and motor efforts are observations only. The controller's own virtual clock advances on requests, including during accelerated runs. A pause freezes timers.
4. Telemetry is sampled from the coordinator's normal terminal status at 120 ms intervals. The last status text may describe an earlier action. The estimate is from its simulated port 5556 publication at 50 Hz. The adapter responds once per control interval, including when a replan requires extra internal iterations. A missing binary, invalid response or timeout stops the run with a visible error. Stop, reset and shutdown release the child.
5. The recording includes `metadata.controller`, `trace[].controller` with controller tick, mode, estimate and error, plus `summary.controller` for counts, transitions and end reason. A controller sample spans two physics ticks. Position error compares the estimate to ground truth at the start of its interval. Transitions are sampled, so short-lived planner states may be absent. The A* check uses entry into AutoTurn or AutoDrive. A separate Rust test exercises a detour and an impassable wall directly.

### Results and discrepancies

The default fixture produced a completed right-turn test and excavation test. A turn ends around 171.4° (the coordinator accepts 0.15 rad error). The excavation test collected about 7.66 L. These are results of the provisional model.

The 900 s mission reached AutoTurn and AutoDrive, then repeated turns and short drives until the deadline. It ended with **FAIL** and no material in the 2027 target. Preserve that diagnostic when comparing builds. A completed competition mission requires both controller completion and material in the target.

| Quantity in metres | Simulated 2027 scene | UMRS preset 1 |
| --- | --- | --- |
| Initial X, Z | 1.00, 0.90 | 0.50, 0.50 |
| Marker X, Z | 0.00, 0.90 | 0.00, 0.00 |
| Berm center X, Z | 5.38, 0.90 | 6.80, 2.57 |
| Bounds X / Z | 0–6.88 / 0–5.00 | −0.20–7.80 / −0.20–3.57 |

Preset 1 initializes its own position, leaving an initial difference of about 0.64 m. Its production mission uses timed placeholders for excavation and dumping. The simulator retains both coordinate systems and records the difference. It does not override these constants, substitute scripted movement, or credit uncommanded soil transfer. The mission timeout alone does not establish which discrepancy caused the replans.
