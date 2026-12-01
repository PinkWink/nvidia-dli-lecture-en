#!/usr/bin/env bash
# Checks your PC before (or after) installing Isaac Sim 5.1.
#
#   bash 01_install/check_env.sh
#
# If you installed Isaac Sim somewhere other than ~/isaacsim:
#   ISAACSIM_PATH=/other/path bash 01_install/check_env.sh

ISAACSIM_PATH="${ISAACSIM_PATH:-$HOME/isaacsim}"
MIN_DRIVER=580      # Official requirement: Linux 580.65.06 or higher
MIN_VRAM_MB=15000   # 16 GB class
MIN_RAM_GB=30       # 32 GB class (shown as about 31)
MIN_DISK_GB=50

fail=0
ok()   { printf '  [PASS] %s\n' "$1"; }
warn() { printf '  [WARN] %s\n' "$1"; }
bad()  { printf '  [FAIL] %s\n' "$1"; fail=1; }

echo "1. Operating system"
os="$(. /etc/os-release && echo "$NAME $VERSION_ID")"
case "$os" in
  "Ubuntu 22.04"|"Ubuntu 24.04") ok "$os" ;;
  *) warn "$os (officially supported: Ubuntu 22.04 / 24.04)" ;;
esac

echo "2. GPU and driver"
if ! command -v nvidia-smi >/dev/null 2>&1; then
  bad "nvidia-smi was not found. Install the NVIDIA driver first."
else
  IFS=',' read -r name driver vram < <(nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader,nounits | head -1)
  name="$(echo "$name" | xargs)"; driver="$(echo "$driver" | xargs)"; vram="$(echo "$vram" | xargs)"
  case "$name" in
    *RTX*) ok "GPU: $name" ;;
    *) bad "GPU: $name (an RTX GPU is required)" ;;
  esac
  if [ "${driver%%.*}" -ge "$MIN_DRIVER" ]; then ok "Driver: $driver"; else bad "Driver: $driver ($MIN_DRIVER or higher required)"; fi
  if [ "$vram" -ge "$MIN_VRAM_MB" ]; then ok "VRAM: $(((vram + 512) / 1024)) GB"; else warn "VRAM: $(((vram + 512) / 1024)) GB (less than 16 GB may not be enough for large scenes)"; fi
fi

echo "3. Memory and disk"
ram_gb=$(awk '/MemTotal/ {printf "%.0f", $2 / 1024 / 1024}' /proc/meminfo)
if [ "$ram_gb" -ge "$MIN_RAM_GB" ]; then ok "RAM: ${ram_gb} GB"; else warn "RAM: ${ram_gb} GB (32 GB recommended)"; fi
disk_gb=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc '0-9')
if [ "$disk_gb" -ge "$MIN_DISK_GB" ]; then ok "Free space in home folder: ${disk_gb} GB"; else bad "Free space in home folder: ${disk_gb} GB (${MIN_DISK_GB} GB or more required)"; fi

echo "4. Isaac Sim"
if [ -x "$ISAACSIM_PATH/isaac-sim.sh" ]; then
  ok "$ISAACSIM_PATH (version $(cut -d- -f1 "$ISAACSIM_PATH/VERSION"))"
else
  warn "Not found at $ISAACSIM_PATH yet. Install it with 01_install/install_isaacsim.sh."
fi

echo
if [ "$fail" -eq 0 ]; then echo "Result: You can proceed."; else echo "Result: Fix the [FAIL] items first."; fi
exit "$fail"
