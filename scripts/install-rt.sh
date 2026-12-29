#!/usr/bin/env bash
# Grant explicit Linux real-time audio scheduling (SCHED_FIFO + memlock) for nt-audio-host.
# Usage: sudo/pkexec ./install-rt.sh [USERNAME] [NT_AUDIO_HOST_BINARY]
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "Please run as root (via pkexec or sudo)." >&2
    exit 1
fi

TARGET_USER="${1:-${PKEXEC_UID:+$(id -nu "$PKEXEC_UID")}}"
if [ -z "$TARGET_USER" ]; then
    TARGET_USER="${SUDO_USER:-}"
fi
HOST_BIN="${2:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/nt-audio-host}"

LIMITS_FILE="/etc/security/limits.d/99-penguin-audio-rt.conf"
cat > "$LIMITS_FILE" <<'EOF'
# PenguinTruck / NT-Seamless low-latency real-time audio scheduling
@audio   -  rtprio     95
@audio   -  memlock    unlimited
EOF
chmod 0644 "$LIMITS_FILE"
echo "[nt-audio-rt] Installed $LIMITS_FILE"

if [ -n "$TARGET_USER" ] && id "$TARGET_USER" >/dev/null 2>&1; then
    if getent group audio >/dev/null 2>&1; then
        if ! id -nG "$TARGET_USER" | tr ' ' '\n' | grep -qx audio; then
            usermod -aG audio "$TARGET_USER"
            echo "[nt-audio-rt] Added $TARGET_USER to group 'audio'"
        else
            echo "[nt-audio-rt] User $TARGET_USER is already in group 'audio'"
        fi
    fi
fi

# Also grant file capabilities so the current login session gets immediate SCHED_FIFO
# without requiring logout/login for PAM limits.d to reload.
if [ -f "$HOST_BIN" ] && command -v setcap >/dev/null 2>&1; then
    setcap cap_sys_nice,cap_ipc_lock+ep "$HOST_BIN"
    echo "[nt-audio-rt] Applied cap_sys_nice,cap_ipc_lock+ep to $HOST_BIN"
fi
HDA_BIN="$(dirname "$HOST_BIN")/nt-hda-host"
if [ -f "$HDA_BIN" ] && command -v setcap >/dev/null 2>&1; then
    setcap cap_sys_nice,cap_ipc_lock+ep "$HDA_BIN"
    echo "[nt-audio-rt] Applied cap_sys_nice,cap_ipc_lock+ep to $HDA_BIN"
fi

# Allow active libvirt/admin users to adjust machine.slice CPUWeight live on cgroup v2
# so VM cpu_shares actually competes against user.slice workloads (not just sibling VMs).
if [ -d /etc/polkit-1/rules.d ]; then
    POLKIT_RULE="/etc/polkit-1/rules.d/50-nt-seamless-vm-cpu.rules"
    cat > "$POLKIT_RULE" <<'EOF'
// Installed by nt-seamless install-rt.sh
// Allows local libvirt/admin users to adjust machine.slice CPUWeight live.
polkit.addRule(function(action, subject) {
    if (action.id === "org.freedesktop.systemd1.manage-units" &&
        action.lookup("unit") === "machine.slice" &&
        action.lookup("verb") === "set-property" &&
        subject.active &&
        (subject.isInGroup("libvirt") || subject.isInGroup("sudo") || subject.isInGroup("wheel"))) {
        return polkit.Result.YES;
    }
});
EOF
    chmod 0644 "$POLKIT_RULE"
    echo "[nt-audio-rt] Installed $POLKIT_RULE"
fi

echo "[nt-audio-rt] Real-time audio & VM CPU slice authorization complete."
