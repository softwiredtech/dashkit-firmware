#!/usr/bin/env bash
#
# Publish a DashKit firmware release to Firebase Storage.
#
# Uploads the .bin and a manifest.json to gs://<BUCKET>/<PREFIX>/, assigning a
# predefined Firebase download token to each object (via the
# firebaseStorageDownloadTokens metadata) so the public download URLs are
# deterministic and match what the DashPilot app expects. This works with the
# default Firebase Storage security rules — no need to make the bucket public.
#
# Also builds the listen-only variant from the same source and publishes it on
# its own track, gs://<BUCKET>/<PREFIX>-readonly/, as dashkit-<version>-readonly.bin
# with its own manifest.json (ota/readonly/manifest.json, same tokens).
#
# Requires: gcloud (Google Cloud SDK), shasum, idf.py (. ./esp-idf/export.sh).
#
# Usage:
#   tools/publish_ota.sh <version> [path-to-bin]
#   e.g. tools/publish_ota.sh 0.0.2 build/dashkit-firmware.bin
#
set -euo pipefail

# Firebase project "dashkit-connect" (default Storage bucket). Releases up to
# 0.1.3 live in the old xreport-f792c.appspot.com bucket, which apps built
# before the move still read.
BUCKET="dashkit-connect.firebasestorage.app"
PREFIX="dashkit"

# These MUST match the tokens baked into the apps + committed manifest:
#   android: FirmwareUpdateRepository.MANIFEST_URL
#   ios:     FirmwareUpdateRepository.manifestURL (FirmwareUpdateManager.swift)
#   firmware: ota/manifest.json (url field)
MANIFEST_TOKEN="68bcc03a-3951-454d-8f35-f5ab06c0ed0a"
BIN_TOKEN="684a672c-53cd-48a4-a325-50e25b807b0b"

VERSION="${1:-}"
BIN="${2:-build/dashkit-firmware.bin}"

if [[ -z "$VERSION" ]]; then
  echo "usage: $0 <version> [path-to-bin]" >&2
  exit 1
fi
if [[ ! -f "$BIN" ]]; then
  echo "firmware binary not found: $BIN" >&2
  echo "(build first with: idf.py build)" >&2
  exit 1
fi

ROOT="$(cd "$(dirname "$0")/.." && pwd)"

# Refuse a build with the Tesla BLE client compiled in. ALLOW_TESLA_BLE=1 overrides.
require_no_tesla_ble() {
  local header="$(dirname "$1")/config/sdkconfig.h"
  [[ "${ALLOW_TESLA_BLE:-}" == "1" ]] && return 0
  if [[ ! -f "$header" ]]; then
    echo "cannot tell if $1 has the Tesla BLE client: no ${header}" >&2
    exit 1
  fi
  if grep -q '^#define CONFIG_DASHKIT_TESLA_BLE 1$' "$header"; then
    echo "$1 has the Tesla BLE client compiled in (CONFIG_DASHKIT_TESLA_BLE=y)." >&2
    echo "Turn it off in that build's sdkconfig and rebuild, or set ALLOW_TESLA_BLE=1." >&2
    exit 1
  fi
}
require_no_tesla_ble "$BIN"
RO_DIR="${ROOT}/build-listen-only"
RO_BIN="${RO_DIR}/dashkit-firmware.bin"

if ! command -v idf.py >/dev/null; then
  echo "idf.py not found: run '. ./esp-idf/export.sh' first" >&2
  exit 1
fi
echo "Building listen-only variant in ${RO_DIR}"
(cd "$ROOT" && idf.py -B "$RO_DIR" -D SDKCONFIG="${RO_DIR}/sdkconfig" \
    -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.listen-only" build)
if ! grep -q '^CONFIG_DASHKIT_LISTEN_ONLY=y$' "${RO_DIR}/sdkconfig"; then
  echo "listen-only build is not listen-only (check ${RO_DIR}/sdkconfig)" >&2
  exit 1
fi
require_no_tesla_ble "$RO_BIN"

# publish <prefix> <bin> <bin-name> <manifest-path> <notes>
publish() {
  local prefix="$1" bin="$2" name="$3" manifest="$4" notes="$5"
  local sha url
  sha=$(shasum -a 256 "$bin" | awk '{print $1}')
  url="https://firebasestorage.googleapis.com/v0/b/${BUCKET}/o/${prefix}%2F${name}?alt=media&token=${BIN_TOKEN}"

  echo "Uploading ${bin} -> gs://${BUCKET}/${prefix}/${name}"
  gcloud storage cp "$bin" "gs://${BUCKET}/${prefix}/${name}" \
      --content-type=application/octet-stream \
      --custom-metadata="firebaseStorageDownloadTokens=${BIN_TOKEN}"

  mkdir -p "$(dirname "$manifest")"
  cat > "$manifest" <<EOF
{
  "version": "${VERSION}",
  "url": "${url}",
  "sha256": "${sha}",
  "notes": "${notes}"
}
EOF

  echo "Uploading manifest -> gs://${BUCKET}/${prefix}/manifest.json"
  gcloud storage cp "$manifest" "gs://${BUCKET}/${prefix}/manifest.json" \
      --content-type=application/json \
      --custom-metadata="firebaseStorageDownloadTokens=${MANIFEST_TOKEN}"

  echo "Published ${VERSION} to ${prefix}/ (sha256=${sha})."
  echo "Manifest URL: https://firebasestorage.googleapis.com/v0/b/${BUCKET}/o/${prefix}%2Fmanifest.json?alt=media&token=${MANIFEST_TOKEN}"
  echo
}

publish "$PREFIX" "$BIN" "dashkit-${VERSION}.bin" \
    "${ROOT}/ota/manifest.json" "OTA update ${VERSION}."
publish "${PREFIX}-readonly" "$RO_BIN" "dashkit-${VERSION}-readonly.bin" \
    "${ROOT}/ota/readonly/manifest.json" "OTA update ${VERSION} (read-only)."
