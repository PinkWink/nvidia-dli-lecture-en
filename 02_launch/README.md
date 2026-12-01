# 2. Launching Isaac Sim and the Screen Layout — Command Sheet

- These are the terminal commands typed in the video, in order. Start after finishing [1. Installation](../01_install/README.md).

## 1. Launch Isaac Sim

```bash
cd ~/isaacsim
./isaac-sim.sh
```

- The first launch takes 5-10 minutes because it builds the shader cache. Wait even if the window is gray. If a "not responding" window appears, click `Wait`.
- It worked if you see a grid and coordinate axes in the center of the screen.
- Closing the terminal you launched it from also shuts down Isaac Sim.
- To quit: close the window, or press `Ctrl` + `C` in the terminal.

## 2. The Three Launchers

| File | What it does |
|---|---|
| `~/isaacsim/isaac-sim.sh` | Opens the screen (GUI) right away |
| `~/isaacsim/isaac-sim.selector.sh` | Opens a window where you choose the app and options to run |
| `~/isaacsim/python.sh` | Runs a script with the Python bundled with Isaac Sim |

## 3. Moving in the Viewport

| Action | How |
|---|---|
| Move forward/back and left/right | Hold the right mouse button and press W, A, S, D |
| Move up/down | Hold the right mouse button and press Q, E |
| Look around | Hold the right mouse button and drag |
| Zoom in/out | Mouse wheel |
| Pan | Hold the middle button (wheel) and drag |
| Go to the selected object | F key |

## 4. Starting from Python

- Close the Isaac Sim window first.

```bash
cd ~/nvidia-dli-lecture
~/isaacsim/python.sh 02_launch/hello_isaacsim.py
```

```text
Isaac Sim version : 5.1.0
Kit version       : 107.3.3+production.229672.69cbf6ad.gl
Up axis           : Z
Length unit       : 1.0 m
```

- Many log lines such as `[Warning]` appear before and after this. That is normal.

### Starting with a Window

```bash
~/isaacsim/python.sh 02_launch/hello_isaacsim.py --gui
```

- Closing the window also ends the script.

## Troubleshooting

| Symptom | Fix |
|---|---|
| The screen layout or settings are messed up | `cd ~/isaacsim && ./isaac-sim.sh --reset-user` |
| It quits while starting, or the screen is garbled | Run `cd ~/isaacsim && ./clear_caches.sh`, then launch again |
| `ModuleNotFoundError: No module named 'isaacsim'` | Run it with `~/isaacsim/python.sh`, not `python3` |

- Next: [3. First Scene](../03_first_scene/README.md)
