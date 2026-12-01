#!/usr/bin/env bash
# Checks that Isaac Sim 5.1 was installed correctly. It looks at the files, then actually starts it once.
#
#   bash 01_install/verify_install.sh
#
# If you installed Isaac Sim somewhere other than ~/isaacsim:
#   ISAACSIM_PATH=/other/path bash 01_install/verify_install.sh

ISAACSIM_PATH="${ISAACSIM_PATH:-$HOME/isaacsim}"
WANT="5.1.0"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG="${TMPDIR:-/tmp}/isaacsim_verify.log"

fail=0
ok()  { printf '  [PASS] %s\n' "$1"; }
bad() { printf '  [FAIL] %s\n' "$1"; fail=1; }

echo "1. Installed files"
for f in isaac-sim.sh python.sh; do
  if [ -x "$ISAACSIM_PATH/$f" ]; then ok "$f"; else bad "$f is missing or not executable ($ISAACSIM_PATH)"; fi
done
version="$(cut -d- -f1 "$ISAACSIM_PATH/VERSION" 2>/dev/null)"
if [ "$version" = "$WANT" ]; then ok "Version $version"; else bad "The version is '$version' (it must be $WANT)"; fi
if [ -e "$ISAACSIM_PATH/extension_examples" ]; then ok "post_install.sh has been run"; else bad "post_install.sh has not been run yet:  cd $ISAACSIM_PATH && ./post_install.sh"; fi

if [ "$fail" -ne 0 ]; then
  echo
  echo "Result: Fix the [FAIL] items first. (Check section 4 'Download and Extract Isaac Sim' again)"
  exit 1
fi

echo "2. Actually starting it (no window; the first time can take a long time)"
start=$(date +%s)
"$ISAACSIM_PATH/python.sh" "$HERE/verify_install.py" > "$LOG" 2>&1
code=$?
took=$(( $(date +%s) - start ))
started="$(grep -a '^VERIFY version' "$LOG" | awk '{print $3}')"
z="$(grep -a '^VERIFY height' "$LOG" | awk '{print $3}')"
if [ -n "$started" ]; then ok "Isaac Sim $started started"; else bad "Isaac Sim did not start"; fi
if [ -n "$z" ] && awk -v z="$z" 'BEGIN { exit !(z < 4.5) }'; then
  ok "Physics simulation: the cube fell from 5.00 m to $z m in 0.5 s"
else
  bad "The physics simulation did not run (cube height: ${z:-unknown})"
fi
if [ "$code" -eq 0 ]; then ok "Exited normally (${took} s)"; else bad "Exited abnormally (exit code $code)"; fi

echo
if [ "$fail" -eq 0 ]; then
  echo "Result: The installation is working."
else
  echo "Result: There are [FAIL] items. Detailed log: $LOG"
fi
exit "$fail"
