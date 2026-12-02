#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
mkdir -p "$REPO_ROOT/.cache/usb-tests"
cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
    -I "$REPO_ROOT/main/usb" \
    "$REPO_ROOT/tools/test/test_usb_protocol.c" \
    -o "$REPO_ROOT/.cache/usb-tests/test_usb_protocol"
"$REPO_ROOT/.cache/usb-tests/test_usb_protocol"
