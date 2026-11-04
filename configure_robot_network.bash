#!/usr/bin/env bash
# Update IPs on an already provisioned robot. No builds or hardware restarts.
set -euo pipefail
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
reader="$repo/bringup/scripts/network_config.py"
network_file=${CBR_NETWORK_CONFIG:-$repo/bringup/config/robot_network.env}
python3 "$reader"
banana="${CBR_BANANA_SSH:-$(python3 "$reader" CBR_BANANA_USER)@$(python3 "$reader" CBR_BANANA_WIFI_IP)}"
rasp="${CBR_RASPBERRY_SSH:-$(python3 "$reader" CBR_RASPBERRY_USER)@$(python3 "$reader" CBR_RASPBERRY_WIFI_IP)}"

# Both bridges and deployment tools read this same file. No ROS build is needed
# on the existing --symlink-install workspaces.
for host in "$banana" "$rasp"; do
    rsync -a "$network_file" \
        "$host":ros2_ws/src/cbr_work/bringup/config/robot_network.env
done

# Only Raspberry's firewall depends on a Wi-Fi address (the allowed notebook).
# Banana's Ethernet/Wi-Fi isolation rules stay unchanged.
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
printf 'add table inet cbr_isolation\nflush table inet cbr_isolation\n' > "$tmp/isolation.nft"
python3 "$repo/bringup/scripts/firewall_rules.py" rasp >> "$tmp/isolation.nft"
rsync -a "$tmp/isolation.nft" "$rasp":.config/cbr/isolation.nft.pending

ssh_options=(-o ConnectTimeout=10)
sudo_options=-n
if [[ -t 0 && -t 1 ]]; then
    ssh_options+=(-t)
    sudo_options=''
else
    ssh_options+=(-o BatchMode=yes)
fi
# All paths and commands are fixed. Only validated IPs appear in the rule file.
if ! ssh "${ssh_options[@]}" "$rasp" "
    sudo $sudo_options /usr/sbin/nft --check --file ~/.config/cbr/isolation.nft.pending &&
    sudo $sudo_options cp -p /etc/cbr/isolation.nft /etc/cbr/isolation.nft.previous &&
    sudo $sudo_options install -m 600 ~/.config/cbr/isolation.nft.pending /etc/cbr/isolation.nft &&
    sudo $sudo_options systemctl reload cbr-firewall.service &&
    systemctl --user try-restart cbr-zenoh.service
"; then
    echo 'Arquivo de IPs enviado; atualização do firewall/bridge não concluída. Confira sudo e se /etc está gravável no Raspberry.' >&2
    exit 1
fi
echo 'IPs atualizados. Se o IP do Raspberry mudou, reabra a bridge do notebook.'
