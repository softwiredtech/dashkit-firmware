#!/usr/bin/env bash
#
# Publish a DashKit firmware release to Firebase Storage.
#
# Two release tracks in the same bucket, one folder each, with their own
# download tokens:
#   prod  gs://<BUCKET>/dashkit/   (what shipped apps read; cannot move)
#   dev   gs://<BUCKET>/dev/
# The track is a required argument; a dev publish only writes under dev/.
#
# Uploads the .bin and a manifest.json to gs://<BUCKET>/<PREFIX>/, assigning a
# predefined Firebase download token to each object (via the
# firebaseStorageDownloadTokens metadata) so the public download URLs are
# deterministic and match what the DashPilot app expects. This works with the
# default Firebase Storage security rules — no need to make the bucket public.
#
# Also builds the listen-only variant from the same source and publishes it
# into the same folder as dashkit-<version>-readonly.bin, described by
# manifest-readonly.json (same tokens). Local manifest copies land in
# ota/ (prod) or ota/dev/ (dev).
#
# Requires: gcloud (Google Cloud SDK), shasum, idf.py (. ./esp-idf/export.sh).
#
# Usage:
#   tools/publish_ota.sh <prod|dev> <version> [path-to-bin]
#   e.g. tools/publish_ota.sh dev 0.3.3 build/dashkit-firmware.bin
#
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# Firebase project "dashkit-connect" (default Storage bucket). Releases up to
# 0.1.3 live in the old xreport-f792c.appspot.com bucket, which apps built
# before the move still read.
BUCKET="dashkit-connect.firebasestorage.app"

TRACK="${1:-}"
VERSION="${2:-}"
BIN="${3:-build/dashkit-firmware.bin}"

case "$TRACK" in
  prod)
    PREFIX="dashkit"
    # These MUST match the tokens baked into the apps:
    #   android: FirmwareUpdateRepository.manifestUrl
    #   ios:     FirmwareUpdateRepository.manifestURL (FirmwareUpdateManager.swift)
    #   web:     web-flasher/flasher.js
    MANIFEST_TOKEN="68bcc03a-3951-454d-8f35-f5ab06c0ed0a"
    BIN_TOKEN="684a672c-53cd-48a4-a325-50e25b807b0b"
    MANIFEST_DIR="${ROOT}/ota"
    ;;
  dev)
    PREFIX="dev"
    MANIFEST_TOKEN="e5f55d13-c79e-46de-ba0b-e2585351a34e"
    BIN_TOKEN="d31c7d0f-578f-4db6-922e-0e444fb52077"
    MANIFEST_DIR="${ROOT}/ota/dev"
    ;;
  *)
    echo "usage: $0 <prod|dev> <version> [path-to-bin]" >&2
    exit 1
    ;;
esac

if [[ -z "$VERSION" ]]; then
  echo "usage: $0 <prod|dev> <version> [path-to-bin]" >&2
  exit 1
fi
if [[ "$TRACK" != "prod" && "$PREFIX" != "$TRACK" ]]; then
  echo "track '${TRACK}' would publish outside ${TRACK}/; refusing" >&2
  exit 1
fi
if [[ ! -f "$BIN" ]]; then
  echo "firmware binary not found: $BIN" >&2
  echo "(build first with: idf.py build)" >&2
  exit 1
fi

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

# publish <bin> <bin-name> <manifest-name> <notes>
publish() {
  local bin="$1" name="$2" manifest_name="$3" notes="$4"
  local manifest="${MANIFEST_DIR}/${manifest_name}" sha url
  sha=$(shasum -a 256 "$bin" | awk '{print $1}')
  url="https://firebasestorage.googleapis.com/v0/b/${BUCKET}/o/${PREFIX}%2F${name}?alt=media&token=${BIN_TOKEN}"

  echo "Uploading ${bin} -> gs://${BUCKET}/${PREFIX}/${name}"
  gcloud storage cp "$bin" "gs://${BUCKET}/${PREFIX}/${name}" \
      --content-type=application/octet-stream \
      --custom-metadata="firebaseStorageDownloadTokens=${BIN_TOKEN}"

  mkdir -p "$MANIFEST_DIR"
  cat > "$manifest" <<EOF
{
  "version": "${VERSION}",
  "url": "${url}",
  "sha256": "${sha}",
  "notes": "${notes}"
}
EOF

  echo "Uploading manifest -> gs://${BUCKET}/${PREFIX}/${manifest_name}"
  gcloud storage cp "$manifest" "gs://${BUCKET}/${PREFIX}/${manifest_name}" \
      --content-type=application/json \
      --custom-metadata="firebaseStorageDownloadTokens=${MANIFEST_TOKEN}"

  echo "Published ${VERSION} to ${TRACK}: gs://${BUCKET}/${PREFIX}/${name} (sha256=${sha})."
  echo "Manifest URL: https://firebasestorage.googleapis.com/v0/b/${BUCKET}/o/${PREFIX}%2F${manifest_name}?alt=media&token=${MANIFEST_TOKEN}"
  echo
}

publish "$BIN" "dashkit-${VERSION}.bin" manifest.json "OTA update ${VERSION}."
publish "$RO_BIN" "dashkit-${VERSION}-readonly.bin" manifest-readonly.json \
    "OTA update ${VERSION} (read-only)."
