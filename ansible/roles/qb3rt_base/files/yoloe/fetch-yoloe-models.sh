#!/bin/bash
# Stage the YOLOE QNN context binaries into this directory for Ansible
# deployment. Source of truth on the dev laptop: ~/QB3rt_rb3/models/
# (AI Hub yoloe_seg exports, V68/QCS6490). Only QAIRT 2.50 builds are
# staged — AI Hub dropped 2.49 so the old coco80/lab qa249 exports can no
# longer be rebuilt, and they need the side-by-side 2.50 runtime under
# /opt/qairt-2.50 (files/qairt250/) which qairt:=auto picks up.
#
#   ansible/roles/qb3rt_base/files/yoloe/fetch-yoloe-models.sh
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="${YOLOE_MODELS_DIR:-$HOME/QB3rt_rb3/models}"

for m in yoloe_mission_qa250.bin; do
    # Files live in per-model subdirs (yoloe_mission/).
    found="$(find "$SRC" -name "$m" -type f | head -1)"
    [ -n "$found" ] || { echo "ERROR: $m not found under $SRC" >&2; exit 1; }
    cp -v "$found" "$HERE/$m"
done
echo "Staged in $HERE — base-config.yml will sync them to /home/ubuntu/models/."
