#!/usr/bin/env bash
# Common entrypoint for systemd and interactive ROS clients. No network mutations.
set -eo pipefail
role=${1:?Use: robot_session.bash banana|rasp|bridge-rasp|bridge-notebook|rviz|mission|status|cancel|result|diagnose}
shift
workspace=${CBR_WORKSPACE:-$HOME/ros2_ws}
case "$role" in
    banana|rasp) profile=$role ;;
    bridge-rasp) profile=rasp ;;
    diagnose)
        profile=${1:-notebook}
        [[ $profile == banana || $profile == rasp || $profile == notebook || $profile == wsl ]] || exit 2
        [[ $# == 0 ]] || shift
        ;;
    bridge-notebook|rviz|mission|status|cancel|result) profile=notebook ;;
    *) echo "Comando desconhecido: $role" >&2; exit 2 ;;
esac
# Native Linux keeps external DDS on loopback. WSL mirrored networking needs
# its SPDP profile so the bundled Cyclone DDS in Zenoh discovers local ROS nodes.
if [[ $profile == notebook ]] && grep -qi microsoft /proc/sys/kernel/osrelease 2>/dev/null; then
    profile=wsl
fi
# User services do not load .bashrc. Reproduce the boards' Python environment
# explicitly so launch prefixes see VIRTUAL_ENV and drivers keep their dependencies.
# Keep bridge and workstation tools on their existing Python environment.
case "$role" in
    banana|rasp)
        if [[ ! -r "$workspace/.venv/bin/activate" || ! -x "$workspace/.venv/bin/python" ]]; then
            printf 'CBR: virtualenv necessária ausente ou inválida: %s/.venv; launch não iniciado.\n' "$workspace" >&2
            exit 1
        fi
        source "$workspace/.venv/bin/activate"
        ;;
esac
source /opt/ros/jazzy/setup.bash
source "$workspace/install/setup.bash"
share=$(ros2 pkg prefix --share bringup)
source "$share/scripts/dds_environment.bash" "$profile"
# Sourcing ROS setup scripts is not safe with nounset on all Jazzy installations.
set -u
case "$role" in
    banana|rasp)
        python3 "$share/scripts/wait_for_ethernet.py" "$role"
        export OVERRIDE_LAUNCH_PROCESS_OUTPUT=own_log
        # Launch drains stdout/stderr to local files; the installed timer rotates logs.
        export RCUTILS_LOGGING_USE_STDOUT=1
        export ROS_LOG_DIR=${ROS_LOG_DIR:-$HOME/.ros/log/cbr-$role}
        mkdir -p "$ROS_LOG_DIR"
        launch=hardware
        [[ $role == rasp ]] && launch=processing
        exec ros2 launch bringup "$launch.launch.py" "$@"
        ;;
    bridge-rasp|bridge-notebook)
        exec python3 "$share/scripts/zenoh_session.py" "${role#bridge-}" "$@"
        ;;
    rviz) exec ros2 launch bringup workstation.launch.py "$@" ;;
    mission)
        plan=${1:?Informe o plan_id, por exemplo cubos_1_2_3}; shift
        exec python3 "$share/scripts/mission_client.py" --plan "$plan" "$@"
        ;;
    cancel|result)
        uuid=${1:?Informe o UUID retornado pelo aceite da missão}
        exec python3 "$share/scripts/mission_client.py" "--$role" "$uuid"
        ;;
    status) exec ros2 service call /mission/get_status std_srvs/srv/Trigger '{}' ;;
    diagnose)
        printenv RMW_IMPLEMENTATION ROS_DOMAIN_ID CYCLONEDDS_URI
        ip -br addr
        ip route
        ss -tunlp
        ros2 node list --no-daemon --spin-time 5
        ros2 action list -t
        ;;
esac
