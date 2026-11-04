#!/usr/bin/env bash
# Requires root. Only our dedicated nft table and service are changed; SSH is untouched.
set -euo pipefail
role=${1:?Use: sudo bash install_network_root.bash banana|rasp}
[[ $role == banana || $role == rasp ]] || exit 2
[[ $EUID == 0 ]] || { echo 'Este passo requer sudo.' >&2; exit 1; }
# Never attempt remount/repair: a read-only root needs explicit maintenance.
for target in /etc /var/lib/systemd; do
    case ",$(findmnt --noheadings --output OPTIONS --target "$target")," in
        *,ro,*) echo "Bloqueado: filesystem de $target está somente leitura. Não remonte automaticamente; faça manutenção antes de aplicar firewall/linger." >&2; exit 1 ;;
    esac
done
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
python3 "$script_dir/network_config.py"
user_key=CBR_BANANA_USER
[[ $role == rasp ]] && user_key=CBR_RASPBERRY_USER
robot_user=$(python3 "$script_dir/network_config.py" "$user_key")
id "$robot_user" >/dev/null
if ! command -v nft >/dev/null; then
    echo 'nftables ausente. Instale-o durante manutenção; este helper não instala pacotes para evitar que scripts de pacote carreguem um firewall global.' >&2
    exit 1
fi
root_dir=/etc/cbr
install -d -m 755 "$root_dir"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
# Declare/flush/repopulate only this table, in one atomic nft transaction.
# The initial declaration is idempotent, including on the first installation.
printf 'add table inet cbr_isolation\nflush table inet cbr_isolation\n' > "$tmp/isolation.nft"
python3 "$script_dir/firewall_rules.py" "$role" >> "$tmp/isolation.nft"
nft --check --file "$tmp/isolation.nft"
if [[ -f "$root_dir/isolation.nft" ]]; then
    cp -p "$root_dir/isolation.nft" "$root_dir/isolation.nft.previous"
fi
install -m 600 "$tmp/isolation.nft" "$root_dir/isolation.nft"
cat > /etc/systemd/system/cbr-firewall.service <<'UNIT'
[Unit]
Description=CBR dedicated DDS and Zenoh firewall table
DefaultDependencies=no
After=local-fs.target
Before=network-pre.target
Wants=network-pre.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/sbin/nft --file /etc/cbr/isolation.nft
ExecReload=/usr/sbin/nft --file /etc/cbr/isolation.nft

[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
# Apply on every invocation, even when the service was already active.
if systemctl is-active --quiet cbr-firewall.service; then
    systemctl reload cbr-firewall.service
else
    systemctl start cbr-firewall.service
fi
systemctl enable cbr-firewall.service
# logind may retain a read-only mount namespace from boot, even after the
# administrator made the host root writable. Its persistent linger state is
# the per-user marker in /var/lib/systemd/linger (systemd 255).
if ! LC_ALL=C loginctl enable-linger "$robot_user" 2>"$tmp/linger.err"; then
    cat "$tmp/linger.err" >&2
    if ! grep -Fq 'Read-only file system' "$tmp/linger.err"; then
        echo 'Firewall aplicado; falha ao habilitar linger. Nenhum serviço do robô iniciado.' >&2
        exit 1
    fi
    install -d -m 755 /var/lib/systemd/linger
    if [[ ! -e "/var/lib/systemd/linger/$robot_user" ]]; then
        install -m 644 /dev/null "/var/lib/systemd/linger/$robot_user"
    fi
fi
if [[ $(loginctl show-user "$robot_user" --property=Linger --value) != yes ]]; then
    echo 'Firewall aplicado e marcador persistido, mas logind ainda não confirmou Linger=yes. Não reinicie logind durante operação; verifique em manutenção.' >&2
    exit 1
fi
nft list table inet cbr_isolation
printf 'Firewall CBR e linger configurados; nenhum launch ou bridge iniciado.\n'
