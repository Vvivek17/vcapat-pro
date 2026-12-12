# Implementation boundary · V-CAPAT PRO

## Working in this build

- Virtual 2000² world, static star clutter, sky/solid/space backgrounds, seeded replay; 1–5 rendered beacons, four beacon profiles and 11 *illustrative* trajectories.
- ROI camera with pan/tilt speed saturation and angular conversion, five atmosphere presets + time-correlated Fourier-spectrum turbulence warp, Gaussian/Poisson/salt-pepper noise, jitter/platform motion and timed occlusion.
- Four genuine CV methods: intensity threshold/centroid, top-hat, correlation template and LK optical flow with reacquisition fallback; automatic method choice heuristic. Confidence-based candidate ranking; constant-velocity Kalman, five-state tracker and anti-windup PID.
- Desktop Qt GUI, browser control room, minimap, plots, live telemetry, settings, nine JSON scenarios, video and webcam inputs (webcam through CLI), ground-truth CSV, headless runs, isolated four-detector comparison, a 20-case stress matrix, 5 px signal-injection self-test, local JSON REST controls, timestamped CSV/JSON/SQLite/PDF/PNG report export and browser ZIP download / anomaly query and Windows build recipe.
- Spec evaluation with explicit N/A when evidence is absent; link-quality and throughput **illustrations**; basic manual WASD control in the desktop app.

## Partial / simplified

- Multi-target: manual click-to-designate and opt-in image-innovation handover work for separated visible beacons. This does not solve the fundamentally ambiguous identity of identical overlapping spots; no priority scheduling or constellation-level coverage model. Ground truth maps image selections to target IDs **only for evaluation**.
- Turbulence: time-correlated Fourier screen with regularized Kolmogorov/von Kármán-like spectrum and frozen-flow shift. Pixel warp is a visual approximation, **not** physical phase-to-intensity propagation or calibrated Cn².
- Point-ahead: configurable 10–40,000 km travel-time compensation, using tracked angular velocity; not an orbital ephemeris and not a certified optical link budget.
- LEO/UAV/HAPS: trajectories are cinematic kinematic approximations, **not** Kepler/SGP4 physics.
- Link meter: Gaussian pointing-loss proxy, **not** a measured BER/SNR calculation.
- Template and flow are classical CV alternatives; no ONNX YOLO model is shipped.
- Report: CSV, indexed SQLite, JSON, PNG charts, text summary, last frame and a one-page **software evidence PDF**. No ISRO certificate or session-video recorder.
- REST: local HTTP control endpoints and polling dashboard; **no WebSocket feed or authentication**. Bind to trusted networks only. Uploaded video capped at 150 MB.

## Not implemented (research / presentation backlog)

Calibrated atmospheric wave-optics propagation; FPA quantum efficiency and dark current; satellite TLE twin; true constellation handover; RL agent; failure prediction; adversarial generator; multi-spectral beacon IDs; calibrated spoof detector; thermal calibration; ground-station network; sensitivity sweeps; Parquet/streaming million-frame storage; LLM reports; plugin loading; stress-suite PDF certificate; achievements; narrated demo; QR companion connection; cinematic replay; audio; automated demo video. The names in the supplied 55-feature vision are a product roadmap, **not an acceptance claim for this version**.

## Known benchmarking cautions

1. Scene/algorithm quality depends on beacon contrast. Rain or dense fog can fail; failure is reported rather than concealed.
2. A target that leaves the camera may not be reacquired by the narrow-search heuristic. Reacquisition `N/A` means no completed loss event, not a guaranteed pass.
3. Browser and desktop modes advance frames at a nominal 30 Hz, while headless mode advances at simulated time without real-time waiting.
4. Frame logs include additional link/point-ahead, selected-beacon ID and correctness fields beyond the baseline columns; wrong-ID locks do not improve the lock-retention score.
5. Scenario seeds reproduce NumPy-generated frames on a consistent library/platform build; bit-identical replay is not guaranteed between OpenCV versions.
