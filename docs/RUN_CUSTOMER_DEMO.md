# Run the ADASenv customer demo on Windows

This guide takes you from a local checkout to live simulation, recorded replay,
and side-by-side comparison. For the five-minute script and talking points, see
the [presenter guide](CUSTOMER_DEMO.md).

## 1. Build the Workbench once

You need Python 3.12 (recommended), Node.js 22.13 or newer, and the repository's
C++ toolchain. Open the repository in VS Code. In CMake Tools, select the
**Release** configuration, then run **CMake: Build**. This builds the bridge
used by the simulation.

Open PowerShell at the repository root. Create the virtual environment only if
you don't already have one:

```powershell
py -3.12 -m venv .venv
```

Install the Python dependencies and build the browser app:

```powershell
.\.venv\Scripts\python.exe -m pip install -e . -r api/requirements.txt
Push-Location workbench
npm.cmd ci
npm.cmd run build
Pop-Location
```

If the Python dependencies, Release bridge, and production frontend are already
in place, skip to step 2.

## 2. Start the local demo server

In **PowerShell terminal 1**, from the repository root, run:

```powershell
# MinGW only: uncomment and adjust this to your compiler runtime directory.
# $env:PATH = 'C:\Tools\mingw64\bin;' + $env:PATH
$env:ADAS_WORKBENCH_RUNS = Join-Path $PWD 'build/customer-demo'
.\.venv\Scripts\python.exe -m uvicorn api.app:app --host 127.0.0.1 --port 8020
```

Keep this terminal open. Wait for Uvicorn to report that it is listening on
port 8020. If your demo server is already running on that port, reuse it rather
than starting a second instance.

## 3. Prepare the recordings before the meeting

In **PowerShell terminal 2**, also at the repository root, run:

```powershell
.\.venv\Scripts\python.exe scripts/prepare_workbench_demo.py --port 8020
```

Wait for both runs to finish. Write down the short IDs printed for **Run A
(Hybrid A\*)** and **Run B (State Lattice)**. These are real simulator recordings
and remain available after restarting the server with the same recording
directory. You can reuse a previously verified pair instead of generating new
recordings each time.

## 4. Show a live run in Chrome

1. Open [http://127.0.0.1:8020/](http://127.0.0.1:8020/) and select **Simulator**.
2. Select **empty perpendicular**, **Slot 0**, and **Hybrid A\* Parking Stack**.
3. Set **Live pacing** to **4× real time**, then click **Launch simulation**.
4. Point out the planned path, driven trail, and advancing tick counter. If
   useful, click **Pause view** to inspect a moment, then **Follow live**. This
   pauses only the viewer, not the simulation.

If you don't want to run live, skip directly to step 5 and introduce the saved
run as a recording.

## 5. Replay and compare the saved runs

1. Open **Run Explorer** and click the short ID for **Run A** in the run table.
   Click **Next step** or drag the replay timeline. Use **Show telemetry charts**
   to inspect the recorded signals.
2. Return to **Run Explorer**. Select the prepared IDs in the **Run A** and
   **Run B** dropdowns, then click **Compare runs**.
3. Drag the shared timeline to about **10 s** to show the two planned paths.
   Switch the signal group to **Goal distance** and click around **45–50 s** on
   the plot to inspect the approach to the target.

The rehearsed episodes show **Completed** for execution and **Not parked** for
the parking result. They reached the tick limit. Present this as a demo of
diagnosis and comparison, not as a successful parking demonstration.

## 6. Stop the demo

Press **Ctrl+C** in terminal 1. This stops the server without deleting the saved
recordings. Keep the server on loopback and share the browser window during the
meeting.

## Quick fixes

| Symptom | What to check |
| --- | --- |
| The browser reports HTTP 503 at the root | Build the frontend in step 1 and restart the server. |
| A stack says **not built** or never connects | Build the Release bridge. For MinGW, check the runtime DLL directory on PATH in terminal 1. |
| Preparation says Workbench is busy | Wait for the active run to complete or cancel it in the Simulator, then retry. |
| The recordings are missing after a restart | Start the server from the repository root with the same `ADAS_WORKBENCH_RUNS` directory as in step 2. |