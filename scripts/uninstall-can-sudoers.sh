#!/usr/bin/env bash

set -euo pipefail

sudo rm -f \
    /etc/sudoers.d/web-base-motor-control

sudo visudo -c

echo "CAN sudoers configuration removed."
