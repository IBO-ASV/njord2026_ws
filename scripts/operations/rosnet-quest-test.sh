#!/usr/bin/env bash
# Isolated Quest viewer test for the current Ground and AGX checkouts.
set -eo pipefail
ops=$(dirname "$(realpath "$0")")
if [[ ${1:-} == --ar ]]; then
    shift
    if [[ " $* " != *" --demo "* ]]; then
        source /opt/ros/jazzy/setup.bash
        source "$ops/agx_dds.bash" ground
    fi
    exec /usr/bin/python3 -sB "$ops/quest_ar/server.py" "$@"
fi
if [[ ${1:-} == --desktop ]]; then
    exec "$HOME/.local/share/njord-quest/bin/python" -Es "$ops/quest_desktop.py"
fi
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
            elif ! /usr/bin/python3 -I "$ops/quest_qr.py" "$run_dir/access" "$url"; then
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
cd "$ops/../../tools/ros2_shell_monitor"
history_file="$HOME/quest_test.sqlite"
if [[ -f "$HOME/ros2_shell_monitor/quest_test.sqlite" ]]; then
    history_file="$HOME/ros2_shell_monitor/quest_test.sqlite"
fi
source /opt/ros/jazzy/setup.bash
source "$ops/agx_dds.bash" ground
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
  --probe-ip ground=192.168.1.1 --probe-ip agx=192.168.1.5 --bind 192.168.1.1 --port 8766 --history "$history_file"
