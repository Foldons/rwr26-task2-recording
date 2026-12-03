#!/usr/bin/env bash
# Copy processed episodes (+ manifest/session/contact sheet) to the training server.
#   scripts/offload.sh ~/rwr26_data/<dataset> [--delete-local]
# Destination: $OFFLOAD_DEST, else config/station.env, else microagi:~/rwr26_data/
# Only processed_*hz is sent (raw/bags stay local). --delete-local removes the
# local processed files AFTER a verified (checksum) second rsync pass.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
[ -f "$REPO/config/station.env" ] && source "$REPO/config/station.env"
DEST="${OFFLOAD_DEST:-microagi:~/rwr26_data/}"
SRC="${1:?usage: offload.sh <dataset_dir> [--delete-local]}"
SRC="${SRC%/}"
NAME="$(basename "$SRC")"

ssh -o ConnectTimeout=8 "${DEST%%:*}" "mkdir -p ${DEST#*:}$NAME" || {
  echo "cannot reach ${DEST%%:*}. Check VPN / ssh key (see README 'Offload'). Data stays local."; exit 1; }

INCL=(--include='processed_*hz/***' --include='processed_*hz_discarded/***' --include='processed_*hz_rejected/***'
      --include='episodes.jsonl' --include='session.json' --include='contact_sheet.jpg' --exclude='*')
rsync -a --partial --info=progress2 "${INCL[@]}" "$SRC/" "$DEST$NAME/"
if [ "${2:-}" = "--delete-local" ]; then
  echo "verifying with checksums..."
  rsync -a --checksum "${INCL[@]}" "$SRC/" "$DEST$NAME/"
  CHANGED=$(rsync -an --checksum --itemize-changes --include='processed_*hz/***' --exclude='*' "$SRC/" "$DEST$NAME/" | grep -c '^>f' || true)
  if [ "$CHANGED" = "0" ]; then
    find "$SRC"/processed_*hz -name '*.h5' -delete
    echo "local processed files deleted (manifest kept)"
  else
    echo "verification found $CHANGED differing files - NOT deleting"
  fi
fi
echo "done -> $DEST$NAME  (on the server: export RWR_IL_DATA_DIR=<that>/processed_10hz)"
