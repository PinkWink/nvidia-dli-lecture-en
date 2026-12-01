# 1. Installing Isaac Sim 5.1 — Command Sheet

- These are the terminal commands typed in the video, in order. Copy and paste them one line at a time.

- Open a terminal: `Ctrl` + `Alt` + `T`
- Paste into the terminal: `Ctrl` + `Shift` + `V`
- Reference environment: Ubuntu 24.04, NVIDIA driver 580 or higher, RTX GPU

## 1. Check the GPU and Driver

```bash
nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv
```

```text
name, driver_version, memory.total [MiB]
NVIDIA GeForce RTX 5060 Ti, 580.126.16, 16311 MiB
```

- It passes if `driver_version` is 580 or higher.

### Install the Driver (only if it is lower than 580 or you get `command not found`)

```bash
sudo apt update
sudo apt install -y nvidia-driver-580-open
sudo reboot
```

- The RTX 50 series must use a driver with `-open` in its name.

## 2. Get the Example Code

```bash
sudo apt install -y git wget unzip
cd ~
git clone https://github.com/PinkWink/nvidia-dli-lecture-en.git nvidia-dli-lecture
cd ~/nvidia-dli-lecture
ls
```

## 3. Check Your PC

```bash
cd ~/nvidia-dli-lecture
bash 01_install/check_env.sh
```

```text
1. Operating system
  [PASS] Ubuntu 24.04
2. GPU and driver
  [PASS] GPU: NVIDIA GeForce RTX 5060 Ti
  [PASS] Driver: 580.126.16
  [PASS] VRAM: 16 GB
3. Memory and disk
  [PASS] RAM: 31 GB
  [PASS] Free space in home folder: 106 GB
4. Isaac Sim
  [WARN] Not found at /home/pw/isaacsim yet. Install it with 01_install/install_isaacsim.sh.

Result: You can proceed.
```

- If there is no `[FAIL]`, go on to the next step. The `[WARN]` in item 4 is normal because Isaac Sim is not installed yet.

## 4. Download and Extract Isaac Sim

- Do only one of Method A and Method B.

### Method A: All at Once with the Script

```bash
cd ~/nvidia-dli-lecture
bash 01_install/install_isaacsim.sh
```

- The download is 8.8 GB, and about 17 GB after extracting. If it is interrupted, run the same command again (it resumes).

### Method B: One Line at a Time by Hand

```bash
cd ~/Downloads
wget -c https://downloads.isaacsim.nvidia.com/isaac-sim-standalone-5.1.0-linux-x86_64.zip
ls -l isaac-sim-standalone-5.1.0-linux-x86_64.zip
```

- If the size is `8768419777`, the download is complete. If it is smaller, run the `wget -c` line again.

```bash
mkdir -p ~/isaacsim
unzip -q ~/Downloads/isaac-sim-standalone-5.1.0-linux-x86_64.zip -d ~/isaacsim
cat ~/isaacsim/VERSION
cd ~/isaacsim
./post_install.sh
```

- It is correct if `VERSION` starts with `5.1.0`.

## 5. Check the Install Location

```bash
bash ~/nvidia-dli-lecture/01_install/check_env.sh
```

- The installation is done when item 4 changes to `[PASS] /home/<your name>/isaacsim (version 5.1.0)`.

## 6. Compatibility Check

```bash
cd ~/isaacsim
./isaac-sim.compatibility_check.sh
```

- It takes about 3 minutes. It passes if the last line is `System checking result: PASSED`. Close the window that opens with it using `CLOSE`.

## 7. Verify the Installation (Actually Start It)

```bash
cd ~/nvidia-dli-lecture
git pull
bash 01_install/verify_install.sh
```

```text
1. Installed files
  [PASS] isaac-sim.sh
  [PASS] python.sh
  [PASS] Version 5.1.0
  [PASS] post_install.sh has been run
2. Actually starting it (no window; the first time can take a long time)
  [PASS] Isaac Sim 5.1.0 started
  [PASS] Physics simulation: the cube fell from 5.00 m to 3.56 m in 0.5 s
  [PASS] Exited normally (6 s)

Result: The installation is working.
```

- You are done if the last line is `Result: The installation is working.`. If there is a `[FAIL]`, follow the instructions on that line.

## Troubleshooting

| Message or symptom | Fix |
|---|---|
| `No such file or directory` | Check your location with `pwd` and the name with `ls` |
| `Permission denied` (`./isaac-sim.sh`) | Extract again with the `unzip` in section 4 |
| `Could not get lock /var/lib/dpkg/lock` | Wait 1-2 minutes, then try again |
| `No space left on device` | Check with `df -h ~`. Once the installation is done, you can delete the zip from `~/Downloads` |
| `unzip` asks `replace ...?` | `A` → `Enter` |

- Next: [2. Launching Isaac Sim and the Screen Layout](../02_launch/README.md)
