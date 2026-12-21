#!/usr/bin/env bash

# 최초 실행 전에 다음 명령으로 실행 권한을 추가하세요.
#
#   chmod +x scripts/install-can-sudoers.sh
#
# 실행:
#
#   ./scripts/install-can-sudoers.sh

set -euo pipefail

if [[ ! -x "$0" ]]
then
    echo "이 스크립트에 실행 권한이 없습니다."
    echo
    echo "다음 명령을 먼저 실행하세요:"
    echo
    echo "  chmod +x scripts/install-can-sudoers.sh"
    echo
    echo "그다음 다시 실행하세요:"
    echo
    echo "  ./scripts/install-can-sudoers.sh"
    exit 1
fi

SUDOERS_TARGET="/etc/sudoers.d/web-base-motor-control"
TEMP_FILE="$(mktemp)"

cleanup()
{
    rm -f "${TEMP_FILE}"
}

trap cleanup EXIT

cat > "${TEMP_FILE}" <<'EOF'
Cmnd_Alias MOTOR_CAN_COMMANDS = \
    /usr/sbin/ip link set can0 down, \
    /usr/sbin/ip link set can0 type can bitrate 1000000 restart-ms 100, \
    /usr/sbin/ip link set can0 up

igrisc ALL=(root) NOPASSWD: MOTOR_CAN_COMMANDS
EOF

echo "Checking sudoers syntax..."

sudo visudo -cf "${TEMP_FILE}"

echo "Installing ${SUDOERS_TARGET}..."

sudo install \
    -o root \
    -g root \
    -m 0440 \
    "${TEMP_FILE}" \
    "${SUDOERS_TARGET}"

echo "Checking complete sudoers configuration..."

sudo visudo -c

echo
echo "CAN sudoers configuration installed successfully."