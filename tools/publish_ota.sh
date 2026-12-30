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
# The version string compiled into each image (esp_app_desc, read by the app
# over BLE) names the track and variant, and the manifest carries the same
# string, so the app can tell what a device runs:
#   prod               0.3.3
#   prod listen-only   0.3.3+listen-only
#   dev                0.3.3-dev.<commit>
#   dev listen-only    0.3.3-dev.<commit>+listen-only
# A prod publish takes a prebuilt image, which must report <version> (bump
# version.txt first). A dev publish builds its own image in build-dev/ from a
# clean checkout, so the commit in the version is the one that was built.
#
# Requires: gcloud (Google Cloud SDK), shasum, idf.py (. ./esp-idf/export.sh).
#
# Usage:
#   tools/publish_ota.sh prod <version> [path-to-bin]
#   tools/publish_ota.sh dev <version>
#   e.g. tools/publish_ota.sh prod 0.3.3 build/dashkit-firmware.bin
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
if [[ ! "$VERSION" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
  echo "version must be MAJOR.MINOR.PATCH, got '${VERSION}'" >&2
  exit 1
fi

if ! command -v idf.py >/dev/null; then
  echo "idf.py not found: run '. ./esp-idf/export.sh' first" >&2
  exit 1
fi

BUILD_VERSION="$VERSION"
if [[ "$TRACK" == "dev" ]]; then
  if [[ -n "${3:-}" ]]; then
    echo "a dev publish builds its own image; drop the path argument" >&2
    exit 1
  fi
  if [[ -n "$(git -C "$ROOT" status --porcelain --untracked-files=no)" ]]; then
    echo "uncommitted changes: a dev version names its commit, so commit first" >&2
    exit 1
  fi
  BUILD_VERSION="${VERSION}-dev.$(git -C "$ROOT" rev-parse --short=7 HEAD)"
fi
RO_VERSION="${BUILD_VERSION}+listen-only"
# esp_app_desc_t.version is char[32]; a longer string is silently truncated.
if (( ${#RO_VERSION} > 31 )); then
  echo "version '${RO_VERSION}' does not fit the 31 characters an image can hold" >&2
  exit 1
fi

# The version string compiled into an app image (esp_app_desc_t.version).
image_version() {
  dd if="$1" bs=1 skip=48 count=32 2>/dev/null | tr -d '\0'
}
require_version() {
  local actual
  actual="$(image_version "$1")"
  if [[ "$actual" != "$2" ]]; then
    echo "$1 reports version '${actual}', expected '$2'" >&2
    exit 1
  fi
}

if [[ "$TRACK" == "dev" ]]; then
  BIN="${ROOT}/build-dev/dashkit-firmware.bin"
  echo "Building ${BUILD_VERSION} in ${ROOT}/build-dev"
  (cd "$ROOT" && idf.py -B "${ROOT}/build-dev" -D PROJECT_VER="$BUILD_VERSION" build)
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
require_version "$BIN" "$BUILD_VERSION"
RO_DIR="${ROOT}/build-listen-only"
RO_BIN="${RO_DIR}/dashkit-firmware.bin"

echo "Building listen-only variant in ${RO_DIR}"
(cd "$ROOT" && idf.py -B "$RO_DIR" -D SDKCONFIG="${RO_DIR}/sdkconfig" \
    -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.listen-only" \
    -D PROJECT_VER="$RO_VERSION" build)
if ! grep -q '^CONFIG_DASHKIT_LISTEN_ONLY=y$' "${RO_DIR}/sdkconfig"; then
  echo "listen-only build is not listen-only (check ${RO_DIR}/sdkconfig)" >&2
  exit 1
fi
require_no_tesla_ble "$RO_BIN"
require_version "$RO_BIN" "$RO_VERSION"

# publish <bin> <bin-name> <manifest-name> <version> <notes>
publish() {
  local bin="$1" name="$2" manifest_name="$3" version="$4" notes="$5"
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
  "version": "${version}",
  "url": "${url}",
  "sha256": "${sha}",
  "notes": "${notes}"
}
EOF

  echo "Uploading manifest -> gs://${BUCKET}/${PREFIX}/${manifest_name}"
  gcloud storage cp "$manifest" "gs://${BUCKET}/${PREFIX}/${manifest_name}" \
      --content-type=application/json \
      --custom-metadata="firebaseStorageDownloadTokens=${MANIFEST_TOKEN}"

  echo "Published ${version} to ${TRACK}: gs://${BUCKET}/${PREFIX}/${name} (sha256=${sha})."
  echo "Manifest URL: https://firebasestorage.googleapis.com/v0/b/${BUCKET}/o/${PREFIX}%2F${manifest_name}?alt=media&token=${MANIFEST_TOKEN}"
  echo
}

publish "$BIN" "dashkit-${BUILD_VERSION}.bin" manifest.json "$BUILD_VERSION" \
    "OTA update ${BUILD_VERSION}."
publish "$RO_BIN" "dashkit-${BUILD_VERSION}-readonly.bin" manifest-readonly.json "$RO_VERSION" \
    "OTA update ${BUILD_VERSION} (read-only)."
