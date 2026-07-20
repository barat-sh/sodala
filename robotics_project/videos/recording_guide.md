# Video Demonstration — Recording Guide

A short (2–4 min) screen recording that demonstrates the simulated task. Because the
demo runs inside CoppeliaSim (and, for the plots, headless), this guide gives an exact
shot list and commands so the video is reproducible.

## Tools
- **CoppeliaSim** (for the 3-D robot view).
- Any screen recorder (OBS Studio, SimpleScreenRecorder, QuickTime).
- Optional: CoppeliaSim's built-in video recorder
  (`Tools ▸ Video recorder`) to capture the scene view directly.

## Preparation
```bash
cd robotics_project
pip install -r requirements.txt
```
Open CoppeliaSim with an **empty scene** (the scene is built programmatically).

## Shot list

| # | Segment (~duration) | What to show | Command / action |
|---|---|---|---|
| 1 | Intro (15 s) | Title slide + one-line problem statement | slide |
| 2 | Scene init (20 s) | Empty CoppeliaSim → run `main.py --online` → UR5, Panda, tables, object, camera appear | `python main.py --online` |
| 3 | Pickup (20 s) | UR5 approaches, gripper closes, object attaches | watch scene |
| 4 | Transfer (15 s) | UR5 carries object to the synchronization point | watch scene |
| 5 | Motion pattern (30 s) | UR5 traces the Lissajous "∞" (then switch to circle) | rerun with `--pattern circle` |
| 6 | Vision tracking (30 s) | Panda's camera view (floating view) with the detected object centred; Panda follows | open the vision-sensor floating view |
| 7 | Live plots (30 s) | Show `report/figures/pixel_error.png` converging, and the 3-D object path | open the PNGs |
| 8 | Results (20 s) | Read out `logs/run_summary.json`: 100 % detection, tracking RMSE | show JSON |
| 9 | Optimization (20 s) | Show `optimization_comparison.png`: time-optimal 5.4× faster | show PNG |
| 10 | Conclusion (10 s) | "Vision-only, decentralized synchronization achieved." | slide |

## Capturing the camera view in CoppeliaSim
Right-click the scene ▸ `Add ▸ Floating view`, then click the vision sensor and
`View ▸ Associate view with selected vision sensor`. This shows exactly what Robot B
sees — ideal for demonstrating the vision-only tracking.

## Headless alternative (no CoppeliaSim)
If recording without the simulator, narrate over the offline run and its figures:
```bash
python main.py --offline --pattern lissajous --duration 30
python report/generate_report_assets.py
```
Then screen-record the generated figures in `report/figures/` and the summary in
`logs/run_summary.json`.

## Export
Encode to MP4 (H.264), 1080p, ≤ 30 fps. Keep the file under `videos/` (e.g.
`videos/demo.mp4`) — it is intentionally git-ignored if large; share via a link in the
submission.
```
