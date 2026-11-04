#!/usr/bin/env bash
# Registers user units only. Explicit enable/start remains an operator action.
set -eo pipefail
role=${1:?Use: install_services.bash banana|rasp}
[[ $role == banana || $role == rasp ]] || exit 2
workspace=${CBR_WORKSPACE:-$HOME/ros2_ws}
source /opt/ros/jazzy/setup.bash
source "$workspace/install/setup.bash"
share=$(ros2 pkg prefix --share bringup)
python3 - "$share" "$workspace" "$role" <<'PY'
from pathlib import Path
import sys
share, workspace, role = sys.argv[1:]
# systemd ExecStart requires quoted arguments; reject ambiguous install paths.
if any(char in workspace + share for char in ' \t\n%"\\'):
    raise SystemExit('Instale o workspace em caminho sem espaços ou escapes systemd')
units = Path.home() / '.config/systemd/user'
units.mkdir(parents=True, exist_ok=True)
config = Path.home() / '.config/cbr'
config.mkdir(parents=True, exist_ok=True)
for template, name in [('cbr-robot.service.in', f'cbr-{role}.service')] + (
        [('cbr-zenoh.service.in', 'cbr-zenoh.service')] if role == 'rasp' else []):
    text = (Path(share) / 'systemd' / template).read_text()
    for key, value in [('ROLE', role), ('WORKSPACE', workspace),
                       ('RUNNER', share + '/scripts/robot_session.bash')]:
        text = text.replace('@' + key + '@', value)
    (units / name).write_text(text)
# Copytruncate keeps launch and rcutils descriptors valid. Timer checks each minute.
logconfig = config / 'logrotate.conf'
logconfig.write_text(f'''"{Path.home()}/.ros/log/cbr-{role}/*.log" "{Path.home()}/.ros/log/cbr-{role}/[0-9][0-9][0-9][0-9]-*/*.log" {{
    size 8M
    rotate 3
    missingok
    notifempty
    copytruncate
    nocompress
}}
''')
cache = Path.home() / '.cache/cbr'
cache.mkdir(parents=True, exist_ok=True)
(units / 'cbr-logrotate.service').write_text(f'''[Unit]
Description=Rotate CBR local logs
[Service]
Type=oneshot
ExecStart=/usr/sbin/logrotate --state {cache}/logrotate.state {logconfig}
''')
(units / 'cbr-logrotate.timer').write_text('''[Unit]
Description=Check CBR log sizes every minute
[Timer]
OnBootSec=1min
OnUnitActiveSec=1min
[Install]
WantedBy=timers.target
''')
print(f'Instalado cbr-{role}.service; nada foi iniciado ou habilitado.')
PY
systemctl --user daemon-reload
