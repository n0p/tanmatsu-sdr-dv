#!/bin/bash
# M17 bring-up on the bench: build, put the build in AppFS (the SD copy is left alone), start it,
# tune to the hotspot in M17 and report; then see whether the WPSD hotspot can send M17 at all.
# Run from the repository root on the host. Output goes to the terminal and to /tmp/m17_bringup.log.
set -u
cd "$(dirname "$0")/.."
exec > >(tee /tmp/m17_bringup.log) 2>&1

# Update the app that is already installed; never add a second copy under another slug.
REV=${1:-28}

B=$HOME/src/tanmatsu/tanmatsu-rftest/badgelink/tools/badgelink.sh
PY=$HOME/src/tanmatsu/tanmatsu-rftest/badgelink/tools/.venv/bin/python
T="timeout 20 $PY tools/tsdr.py"
# WPSD credentials are never stored in the repository. Put the password in
# SSHPASS for the optional capability probe at the end of the script.
if [ -n "${SSHPASS:-}" ]; then
    WPSD="sshpass -e ssh -o StrictHostKeyChecking=no ${WPSD_USER:-pi-star}@${WPSD_HOST:-10.1.2.142}"
else
    WPSD=
fi

echo "=== build"
IDF_PATH=$HOME/src/tanmatsu/esp-idf IDF_TOOLS_PATH=$HOME/.espressif \
IDF_SOURCE=$HOME/src/tanmatsu/esp-idf/export.sh make build > /tmp/m17_build.log 2>&1
grep -E "error|warning: .*(m17|codec2|digi_app)|Project build complete" /tmp/m17_build.log | head -40
grep -q "Project build complete" /tmp/m17_build.log || { echo "BUILD FAILED, full log: /tmp/m17_build.log"; exit 1; }
ls -l build/tanmatsu/application.bin

echo "=== deploy to AppFS (revision $REV) and start"
"$PY" ~/.cache/tsdr-deploy/to_badgelink.py || exit 1
$B appfs upload nl.tanmatsu.sdr-dv "SDR DMR/TETRA" "$REV" build/tanmatsu/application.bin 2>&1 | tail -1
$B start nl.tanmatsu.sdr-dv 2>&1 | tail -1
for i in $(seq 30); do ls /dev/serial/by-id/ 2>/dev/null | grep -v 7C:2C | grep -q JTAG && break; sleep 1; done
sleep 6

echo "=== M17 on 430.400 MHz"
$T cmd freq 430400000 2>&1 | tail -1
$T cmd mode M17 2>&1 | tail -1
sleep 5
$T cmd stat 2>&1 | grep -E "^#STAT|^#DEC"
echo "--- 20 s of log (errors, memory, CPU)"
timeout 30 $PY tools/tsdr.py log 20 2>&1 | grep -iE "m17|codec|error|memory|PROF|drops" | tail -15
$T cmd stat 2>&1 | grep -E "^#STAT" | sed 's/.*\(drops=[0-9]*\).*\(cpu=[0-9]*\).*\(dec=[0-9]*\).*/\1 \2 \3/'

echo "=== can the WPSD send M17?"
if [ -n "$WPSD" ]; then
    $WPSD 'grep -n -A3 "^\[M17\]" /etc/mmdvmhost; grep -c M17 /usr/local/bin/MMDVMHost 2>/dev/null;
           ls /usr/local/bin | grep -i m17; ls /etc | grep -i m17;
           grep -iE "protocol|version|M17" /var/log/pi-star/MMDVM-$(date +%F).log 2>/dev/null | grep -iE "M17|modem.*version|protocol" | tail -5' 2>&1 | head -30
else
    echo "Skipped: set SSHPASS (and optionally WPSD_USER/WPSD_HOST) to probe the hotspot."
fi
echo "=== done; log in /tmp/m17_bringup.log"
