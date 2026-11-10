# ROG Ally DSU — GUI edition

A standalone Windows DSU/Cemuhook gyroscope server for the ROG Ally. The GUI replaces the separate console window and embeds the live log. It retains the separate WinRT sensor process so UDP packets continue streaming even when the Ally isn't moving.

## Install (no Python)

Download **ROGAllyDSU.exe** from [Releases](https://github.com/captmicr0/ROGAllyDSU/releases) after GitHub Actions builds this update. Double-click the EXE. The GUI starts the server automatically. Point Eden/Yuzu/PadTest/Dolphin to **127.0.0.1:26760**, controller **slot 0**.

The executable is built by GitHub Actions on `windows-latest` with PyInstaller `--onefile --windowed`. This means there is **no additional console window** and no local Python installation requirement.

## GUI controls

| Control | Function |
|---|---|
| Input sensor axis | Choose the source for each DSU output: Accel X/Y/Z for accelerometer outputs; Gyro X/Y/Z for Pitch, Yaw and Roll |
| Reverse | Negate the selected source axis for that output; default reverses Pitch |
| Axis sensitivity (×) | Multiply that output independently; e.g., `0.5` for half speed, `2` for double speed |
| Overall sensitivity (×) | Multiply all six outputs, in addition to their individual sensitivities |
| Apply mapping | Update mapping while the DSU server is running; no sensor worker restart required |
| Save settings | Persist mappings, sensitivities and server settings to `%APPDATA%\ROGAllyDSU\settings.json` |
| Reset mapping | Set Accel XYZ and Gyro XYZ to their direct mapping with reversed Pitch |
| Start / Stop | Start or stop the UDP DSU server |
| Server log | View sensor worker messages, client registration, UDP throughput, and errors inside the GUI |

**Default gyro**: `Pitch = -Gyro X`, `Yaw = Gyro Y`, `Roll = Gyro Z`. **Default accelerometer**: direct XYZ. All individual and overall sensitivity multipliers default to `1.0`.

Changing bind IP, port, send rate, poll rate or Demo requires stopping and starting the server. Changing mappings takes effect with **Apply mapping** even while the server is running.

**Sensor reading units**: WinRT gyro degrees/s; acceleration g. To avoid mixing unlike units, accelerometer outputs select only accelerometer inputs and gyroscope outputs select only gyro inputs.

## Useful options

- `--send-rate 250` : 250 DSU messages per second instead of 125
- `--poll-rate 250` : request 250 WinRT sensor polls per second (actual sensor sampling is driver-dependent)
- `--sensitivity 0.5` : half gyro angular velocity
- `--accel-sensitivity 0.5` : half accelerometer values
- `--axes direct` : use direct WinRT X,Y,Z accelerometer mapping instead of the previous script's Y,Z,X remapping; gyro remains X,Y,Z -> pitch,yaw,roll
- `--pitch-sign 1` : use the old pitch direction. standard is inverted for yuzu.
- `--no-accel` : zero accelerometer output if the accelerometer isn't available
- `--no-gyro` : zero gyroscope output
- `--timeout 30` : retain inactive subscriptions 30 seconds instead of 15
- `--verbose` : log rejected DSU packets
- `--demo` : synthetic gyro input to test network functionality, without requiring Windows/winsdk
- `--host 0.0.0.0` : listen on all IPv4 interfaces

For example: `py ally_dsu.py --send-rate 250 --poll-rate 250 --verbose`

## Build / development

On Windows, for source execution:

```powershell
py -m pip install winsdk
py ally_gui.py
```

Run `py ally_gui.py --demo` to test the GUI and DSU transport without sensor hardware. To test the DSU protocol, run `py probe_dsu.py --seconds 5` in another terminal.

Run tests:

```powershell
py -m unittest -v test_ally_dsu test_motion_mapping
```

GitHub workflow `.github/workflows/build-windows.yml` builds the GUI as `ROGAllyDSU.exe`, uploads an Actions artifact ZIP, and publishes the standalone EXE directly to Releases on pushes to `main` (prereleases) and `v*` tags (versioned releases). The Windows runner uses `--demo` to test packaging and DSU traffic without a physical gyroscope.

## Technical notes

- DSU server uses a UDP socket in a thread in the GUI process, and WinRT gyroscope/accelerometer reads occur in a separate spawned OS process.
- Raw WinRT data is transferred through shared memory; the server applies the mapping from the GUI immediately before composing each DSU packet.
- The GUI logs from both processes are delivered using a multiprocessing logging queue.
- The `--pitch-sign` CLI flag remains available if running the original command-line server with `py ally_dsu.py`; the GUI provides the equivalent per-axis **Reverse** setting.
- On Windows, UDP connection reset errors from emulator Test Server requests are suppressed/ignored.
- This repository patch has been unit/integration tested on Linux with simulated sensors; the PyInstaller GUI build and hardware sensor access must be verified by its GitHub Windows job and then on an Ally.
