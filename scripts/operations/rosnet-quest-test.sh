#!/usr/bin/env bash
# Isolated Quest viewer test for the current Ground and AGX checkouts.
set -eo pipefail
unit=rosnet-quest-test
url=http://192.168.1.1:8766/
run_dir=${XDG_RUNTIME_DIR:?}/$unit

# systemd creates a private directory and removes it when the dashboard stops.
if [[ ${RUNTIME_DIRECTORY:-} != "$run_dir" ]]; then
    if [[ ${1:-} == --stop ]]; then
        systemctl --user stop "$unit"
        exit
    fi
    if ! systemctl --user is-active --quiet "$unit"; then
        systemd-run --user --quiet --collect --unit="$unit" \
            -p RuntimeDirectory="$unit" -p RuntimeDirectoryMode=0700 -p UMask=0077 \
            /bin/bash -c 'exec "$0" > "$RUNTIME_DIRECTORY/access"' "$(realpath "$0")" ||
            systemctl --user is-active --quiet "$unit"
    fi
    # monitor.py prints the bare URL only after bind() and initialization succeed.
    for _ in {1..60}; do
        systemctl --user is-active --quiet "$unit" || break
        if grep -Fxq "$url" "$run_dir/access" 2>/dev/null; then
            grep '^Quest ' "$run_dir/access"
            if [[ ${1:-} == --key ]]; then
                grep '^ROSNET_KEY ' "$run_dir/access"
            elif ! /usr/bin/python3 -I - "$run_dir/access" "$url" <<'PYQR'
import sys
import cv2

with open(sys.argv[1]) as access:
    key = next(line.split()[1] for line in access if line.startswith("ROSNET_KEY "))
qr = cv2.QRCodeEncoder_create().encode(sys.argv[2] + "#panel?key=" + key)
# OpenCV includes two white modules. Add two more and pad to an even height.
qr = cv2.copyMakeBorder(qr, 2, 3, 2, 2, cv2.BORDER_CONSTANT, value=255)
for top, bottom in zip(qr[::2], qr[1::2]):
    row = "".join("█▄▀ "[int(a > 0) + 2 * int(b > 0)] for a, b in zip(top, bottom))
    print("\033[30;107m" + row + "\033[0m")
PYQR
            then
                echo "QRコードを生成できません。手入力するには ~/rosnet-quest-test.sh --key を実行してください。" >&2
                exit 1
            fi
            echo "停止するには ~/rosnet-quest-test.sh --stop を実行してください。"
            exit 0
        fi
        sleep .1
    done
    echo "監視画面を起動できませんでした。journalctl --user -u $unit -n 15 でログを確認してください。" >&2
    exit 1
fi
cd ~/ros2_shell_monitor
source /opt/ros/jazzy/setup.bash
source ~/njord2026_ws/scripts/operations/agx_dds.bash ground
export ROS_DOMAIN_ID=93
host=ibo@ibo-agx-orin
# Recreate the AGX probe on each SSH connection. No separate node or fixed PID.
setup='source /opt/ros/jazzy/setup.bash
source ~/njord2026_ws/scripts/agx_dds.bash vessel
export ROS_DOMAIN_ID=93'
ROSNET_KEY=$(python3 -c 'import secrets; print(secrets.token_hex(6))')
export ROSNET_KEY
printf 'Quest  %s#panel\nROSNET_KEY  %s\n' "$url" "$ROSNET_KEY"
exec python3 -B monitor.py dashboard --local ground --ssh "agx=$host" --ssh-init "$setup" \
  --probe-ip ground=192.168.1.1 --probe-ip agx=192.168.1.5 --bind 192.168.1.1 --port 8766 --history ./quest_test.sqlite
