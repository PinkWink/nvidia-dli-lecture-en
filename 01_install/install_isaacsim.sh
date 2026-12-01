#!/usr/bin/env bash
# Downloads Isaac Sim 5.1.0 (Linux x86_64) and installs it in ~/isaacsim.
#
#   bash 01_install/install_isaacsim.sh
#
# The download is about 8.8 GB, and about 17 GB after extracting. If it is interrupted, run it again (it resumes).
# To change the install location:  ISAACSIM_PATH=/other/path bash 01_install/install_isaacsim.sh
set -euo pipefail

VERSION="5.1.0"
ZIP="isaac-sim-standalone-${VERSION}-linux-x86_64.zip"
URL="https://downloads.isaacsim.nvidia.com/${ZIP}"
ZIP_BYTES=8768419777
ISAACSIM_PATH="${ISAACSIM_PATH:-$HOME/isaacsim}"
DOWNLOAD_DIR="${DOWNLOAD_DIR:-$HOME/Downloads}"

if [ -e "$ISAACSIM_PATH/isaac-sim.sh" ]; then
  echo "Already installed: $ISAACSIM_PATH ($(cat "$ISAACSIM_PATH/VERSION"))"
  exit 0
fi

for tool in wget unzip; do
  command -v "$tool" >/dev/null 2>&1 || { echo "$tool was not found:  sudo apt install -y wget unzip"; exit 1; }
done

mkdir -p "$DOWNLOAD_DIR"
echo "[1/3] Downloading: $DOWNLOAD_DIR/$ZIP"
wget -c -P "$DOWNLOAD_DIR" "$URL"
size=$(stat -c %s "$DOWNLOAD_DIR/$ZIP")
if [ "$size" -ne "$ZIP_BYTES" ]; then
  echo "The file size does not match ($size, expected $ZIP_BYTES). Run this again to resume the download."
  exit 1
fi

echo "[2/3] Extracting: $ISAACSIM_PATH (1-2 minutes)"
mkdir -p "$ISAACSIM_PATH"
unzip -q "$DOWNLOAD_DIR/$ZIP" -d "$ISAACSIM_PATH"

echo "[3/3] Finishing the installation (post_install.sh)"
(cd "$ISAACSIM_PATH" && ./post_install.sh)

echo
echo "Installation complete: $ISAACSIM_PATH ($(cat "$ISAACSIM_PATH/VERSION"))"
echo "Next: $ISAACSIM_PATH/isaac-sim.compatibility_check.sh  →  $ISAACSIM_PATH/isaac-sim.sh"
