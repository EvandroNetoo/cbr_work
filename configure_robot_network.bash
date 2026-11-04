#!/usr/bin/env bash
# Run after editing bringup/config/robot_network.env. Never starts physical launches.
set -euo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
reader="$repo/bringup/scripts/network_config.py"
python3 "$reader"
banana="${CBR_BANANA_SSH:-$(python3 "$reader" CBR_BANANA_USER)@$(python3 "$reader" CBR_BANANA_WIFI_IP)}"
rasp="${CBR_RASPBERRY_SSH:-$(python3 "$reader" CBR_RASPBERRY_USER)@$(python3 "$reader" CBR_RASPBERRY_WIFI_IP)}"
# Install newly added config/scripts locally as well (only bringup).
(
    cd "${CBR_WORKSPACE:-$HOME/ros2_ws}"
    set +u  # Jazzy setup scripts read optional variables without defaults.
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    colcon build --packages-select bringup --symlink-install --executor sequential --event-handlers console_cohesion+
)
bash "$repo/deploy_robot.sh"
pending=0
for role in banana rasp; do
    host=$banana
    [[ $role == rasp ]] && host=$rasp
    # role is one of two literal tokens; host/user values are strictly validated.
    ssh -o BatchMode=yes -o ConnectTimeout=10 "$host" bash -s -- "$role" <<'REMOTE'
set -eo pipefail
role=$1
cd ~/ros2_ws
source .venv/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --packages-select bringup --symlink-install --executor sequential --event-handlers console_cohesion+
bash src/cbr_work/bringup/scripts/install_services.bash "$role"
systemctl --user enable --now cbr-logrotate.timer
REMOTE
    # Interactive operators can authenticate sudo. Automated runs fail without prompting.
    if [[ -t 0 && -t 1 ]]; then
        if ! ssh -t "$host" "sudo bash ~/ros2_ws/src/cbr_work/bringup/scripts/install_network_root.bash $role"; then
            pending=1
        fi
    elif ! ssh -o BatchMode=yes "$host" "sudo -n bash ~/ros2_ws/src/cbr_work/bringup/scripts/install_network_root.bash $role"; then
        pending=1
        printf '\nPENDENTE (senha sudo): ssh -t %s "sudo bash ~/ros2_ws/src/cbr_work/bringup/scripts/install_network_root.bash %s"\n\n' "$host" "$role" >&2
    fi
done
if [[ $pending != 0 ]]; then
    echo 'Serviços de usuário preparados; firewall/linger pendentes onde a etapa administrativa não foi concluída.' >&2
    exit 3
fi
# Refresh an already running monitoring bridge only; never start a stopped bridge.
ssh -o BatchMode=yes "$rasp" 'systemctl --user try-restart cbr-zenoh.service'
echo 'Configuração aplicada. Hardware e processamento não foram iniciados nem reiniciados.'
