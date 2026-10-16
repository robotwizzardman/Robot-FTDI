#!/bin/bash
# Linux: budowanie programu + instalacja reguly udev dla FT232H.
# Uzycie: ./setup_linux.sh
set -e
cd "$(dirname "$0")"

make

RULE_SRC=tools/linux/99-robot-ft232h.rules
RULE_DST=/etc/udev/rules.d/99-robot-ft232h.rules

if cmp -s "$RULE_SRC" "$RULE_DST"; then
    echo "Regula udev aktualna."
else
    make udev
fi
