# V-CAPAT PRO · v0.2.0

**Virtual Camera Acquisition, Pointing And Tracking — a reproducible FSOC coarse-alignment laboratory.**

A real, runnable Python prototype with a PySide6 desktop control room, a browser-based control room, a common CV/tracking engine, deterministic scenarios, MP4/webcam inputs and automatically exported evidence. **This is not a claim that all 55 proposed research features are complete.** The implementation boundary is detailed in [docs/Implementation_Status.md](docs/Implementation_Status.md).

## Quick start

Python 3.10–3.13. Install with `python -m pip install -r requirements.txt` (the web/headless modes only need NumPy, OpenCV and Matplotlib).

```bash
python main.py --web --host 0.0.0.0 --port 8000   # browser control room
python main.py                                   # PySide6 desktop app
python main.py --headless --frames 300           # deterministic report
python main.py --video assets/sample_beacon.mp4 --ground-truth assets/sample_beacon.csv --headless --frames 120
python -m pytest -q
```

Browser: `http://localhost:8000`. Choose a scenario, tune noise/atmosphere/speed/detector, pause or restart, upload video and ground truth, then **Export report**. Desktop: same core pipeline, configurable tabs, live error plot, minimap, video file dialog and screenshot. Space enables/disables manual camera control; WASD/arrows pan/tilt in manual mode.

## Scientific scope and important definitions

The virtual world is generated once at 2000×2000 and cropped by a moving 640×480 camera. Pixel/angular conversion is `error_deg = error_px × FOV_deg / resolution_px`. The target renderer and detector are separate: detection never reads truth. Pipeline: noise/atmosphere → CV candidates → intensity-weighted centroid → Kalman state estimate → dual PID → pan/tilt camera. Simulator truth is used **only for evaluation**. External footage never receives invented ground truth.

* **Centroid error** = distance between detected beacon and labelled truth in the **camera frame**.
* **Pointing error** = distance between truth and camera-frame centre. In simulator mode the 10 px check uses pointing RMSE; in external video mode the camera cannot move, so the 10 px check uses centroid RMSE instead.
* **Lock retention** = visible frames with `LOCKED` **on the designated beacon** / all visible frames. Thus initial acquisition also affects the rate.
* **Acquisition** = simulation/video elapsed time until three successive detections produce `LOCKED`.
* **Reacquisition** = time from confirmed lock loss (after five misses) until lock recovery; `N/A` if no loss/recovery was observed.
* **Processing FPS** = 1000 / average pipeline milliseconds; this is **not** input FPS or UI refresh rate.
* `N/A` is not a pass. The link meter is a qualitative beam-pointing illustration, not a calibrated SNR/BER or orbital model.

Ground truth CSV columns: `frame,timestamp_s,gt_x,gt_y,visible` with **zero-based** `frame` indices. CSV coordinates are in the input video pixel frame. `visible` accepts 1/0, true/false or yes/no. Video mode bypasses the PTZ camera. Export folders are timestamped under `reports/` and include per-frame CSV and indexed SQLite, summary/compliance JSON, a software evidence PDF, scenario snapshot, events, charts and annotated last frame. The browser control room also downloads the session as a ZIP and queries error outliers from SQLite.

Additional controls: point-ahead prediction with a selectable link distance (10–40,000 km), click-to-designate and optional image-triggered beacon handover, time-correlated Fourier turbulence, toggleable X-Ray detection view, video seek/step, four-detector comparison, a 20-case seeded stress matrix and a 5 px signal-injection self-test. See [User Manual](docs/User_Manual.md) and [Technical Report](docs/Technical_Report.md).

## Software layout

`vcapat/config.py` validated scenario schema · `simulation.py` world/camera/disturbances · `trajectories.py` motion · `tracking.py` CV/Kalman/PID · `physics.py` phase screen and lead angle · `engine.py` unified execution · `reporting.py` exports · `evidence.py` indexed SQLite and PDF · `web.py` HTTP control room · `web_ui.html` local frontend · `desktop.py` Qt desktop · `scenarios/` nine JSON presets · `experiments.py` seeded detector comparison/stress/injection · `tests/` regression checks.

## Build for Windows

Run `build.bat` on Windows with Python 3.11 and build dependencies. PyInstaller output is created under `dist/VCAPAT_PRO/` by default; validate the executable on a clean target PC. No Windows `.exe` has been compiled or verified inside this Linux workspace. For a single-file build, add `--onefile` to the PyInstaller invocation after testing startup time.

## Limitations

The nine named presets are reproducible **illustrative motion models**, not validated orbital propagation. Multi-target designation and auto-handover are image-triggered, not guaranteed identity recognition: identical overlapping beacons remain ambiguous. The phase-screen turbulence uses a Kolmogorov-like spectrum and frozen-flow correlation, but its pixel warp is not calibrated to Cn². The point-ahead model uses tracked angular rate and assumed light travel time; it is not orbit-derived. The PDF is **software-generated evidence, not ISRO certification**. YOLO, RL, TLE, QR dashboard, audio and an auto-produced 3-minute demo are **not included**. The desktop GUI requires PySide6; the web control room is included for remote demonstrations.
