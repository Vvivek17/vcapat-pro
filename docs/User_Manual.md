# V-CAPAT PRO · User manual

## 1. Install and launch

Install Python 3.10–3.13. In the project directory run `python -m pip install -r requirements.txt`. Start the desktop app with `python main.py`, or the browser control room with `python main.py --web --port 8000` and open `http://localhost:8000`. The browser frontend uses local server APIs and requires no internet. Use `python main.py --headless --frames 300` for a reproducible 10-second simulated run at 30 Hz. On Windows, run `build.bat` to build with PyInstaller, then test the generated executable on a clean machine. In a packaged build, default output goes to `Documents/VCAPAT_PRO/reports`.

## 2. A first mission

1. Start **Easy · Clear Orbit**. Watch the green selected-candidate box and red centroid move toward the cyan centre reticle. The status changes `SEARCHING → ACQUIRING → LOCKED` after three detections.
2. Read the right-hand **telemetry**: FPS is pipeline throughput; pointing error measures target-to-centre distance; centroid error compares the detector with simulator truth.
3. Check the world minimap. The cyan rectangle is the camera FOV; the green dot is the target.
4. Pause and **Export report**. Open the timestamped folder under `reports/` for `frames.csv`, `frames.sqlite`, `summary.json`, `compliance.json`, `certificate.pdf`, charts and a final annotated image. The PDF is a software report, not official certification.
5. Select **Medium · Fog / Figure Eight**, then **Hard · Full Chaos**. Failing tests are visible; no metric is fabricated to force compliance.

## 3. Browser controls

The top section selects one of nine seeded scenarios and a detector. Toggle X-Ray to see scored CV candidates, a binary mask and Kalman uncertainty. In a multi-beacon simulator scene, click a candidate in the viewport to designate it. Opt-in automatic handover selects an alternate on a large image innovation; identical crossing targets can be confused. Mission configuration changes target trajectory/speed, atmosphere, Gaussian noise, jitter and detector. **Apply configuration** restarts deterministically. The experiment buttons run an isolated four-detector comparison, a 20-case stress matrix, or a known 5-pixel signal-injection self-test. Results appear in a dialog and are saved under `reports/experiment_*/`. Click **Download report ZIP** to download the last session evidence; **Query anomalies** retrieves indexed error outliers from SQLite. Experiments do not disturb the active live session.

**Open video** uploads MP4/MOV/AVI. Use Pause, Step and the seek slider. Seeking starts a new benchmark segment and clears previous metrics. **Load truth CSV** after opening a video to compute accuracy. Uploads are capped at 150 MB. The local server has no authentication: do not expose it on untrusted networks.

## 4. Desktop controls

Choose a scenario/detector; open the tabbed Settings dialog for world, target, camera, link and environment controls. The Link tab enables light-travel point-ahead compensation and sets its assumed distance. Pause/Resume, Reset, Open video, Load truth CSV, Export report and Screenshot are at the bottom. Press **Space** to toggle manual pan/tilt mode; **WASD/arrow keys** command maximum signed motor speed while pressed. Releasing a key stops the motor. These keys work while the main window has keyboard focus.

## 5. Input/output contracts

Ground truth uses a zero-based frame number in the original video coordinates:

```csv
frame,timestamp_s,gt_x,gt_y,visible
0,0.0000,321.5,202.0,1
1,0.0333,322.1,202.4,1
```

Bundled `assets/sample_beacon.mp4` and `.csv` form a matched example. Example command:

```bash
python main.py --video assets/sample_beacon.mp4 --ground-truth assets/sample_beacon.csv --headless --frames 120
```

`frames.csv` contains frame/time/source/ground truth/detection/filter/confidence/visibility/lock/error/pan/tilt/processing/noise/atmosphere fields and `link_quality`. The saved config and seed allow a repeat run. Video without CSV has `null` accuracy, not zero error. The external-video accuracy gate is **centroid RMSE ≤10 px** because the physical camera cannot be steered after recording. Simulator accuracy uses **pointing RMSE ≤10 px**.

## 6. API reference (trusted local network only)

`GET /api/state` full metrics and scenario; `GET /api/frame` JPEG; `GET /api/presets`; `POST /api/control` with `{"action":"pause|start|reset|step|seek|export"}` (`seek` also needs `frame`); `POST /api/scenario` with `id`; `POST /api/config` partial scenario sections; `POST /api/video` binary video with `X-Extension: .mp4`; `POST /api/ground-truth` with `{"csv":"..."}`; `POST /api/compare`, `/api/stress`, `/api/validate`; `POST /target/change` with image-space `x,y` designates a CV candidate; `GET /api/query?min_error=10&metric=pointing` queries indexed evidence; `GET /api/report.zip` downloads the last export. Convenience `GET /metrics`, `GET /frame`, `POST /simulation/start` and `/simulation/stop` are also supported. No WebSocket push is claimed; the browser polls every 250 ms.

## 7. Troubleshooting

- **Qt library missing on Linux:** install your distribution's Qt/xkbcommon runtime libraries, or run `--web`; installing PySide6 alone does not provide every system library.
- **No video frames:** check codec support in the installed OpenCV build; try the bundled MP4 first.
- **Benchmark reports N/A:** check that the truth CSV matches the video and uses zero-based frame IDs.
- **No lock in fog/noise:** reduce noise or increase beacon brightness/size; failures are intentional evidence.
- **Camera loses target:** a narrow Kalman-guided search is implemented, but recovery from long occlusions is not guaranteed.
- **Remote browser unavailable:** pass `--host 0.0.0.0`; confirm local firewall/network access. Do not publish the unauthenticated API to the internet.
