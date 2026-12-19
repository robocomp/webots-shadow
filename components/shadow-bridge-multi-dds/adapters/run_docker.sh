#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
engine=${1:?expected isaac or habitat}
case "$engine" in
  isaac)
    image=nvcr.io/nvidia/isaac-sim:5.1.0
    python=/isaac-sim/python.sh
    test -f .runtime/scene/apartment.usdc || { echo "Export with --usd first" >&2; exit 1; }
    if [[ ${ACCEPT_EULA:-} != Y ]]; then
        echo "Isaac requires your acceptance of NVIDIA's license before launch. See adapters/README.md." >&2
        exit 1
    fi
    extra=(--env ACCEPT_EULA --user 1234:1234)
    ;;
  habitat)
    image=shadow-habitat:0.3.3
    python=/opt/habitat/bin/python
    extra=(--user "$(id -u):$(id -g)")
    ;;
  *) exit 2 ;;
esac
test -f .runtime/scene/scene.json
mkdir -p .runtime/ipc
chmod 2770 .runtime/ipc
exec docker run --rm --gpus all --shm-size=256m --network none \
    --group-add "$(id -g)" "${extra[@]}" \
    -e NVIDIA_DRIVER_CAPABILITIES=compute,graphics,utility \
    -v "$PWD/adapters:/shadow/adapters:ro" \
    -v "$PWD/.runtime/scene:/shadow/scene:ro" \
    -v "$PWD/.runtime/ipc:/shadow/ipc:rw" \
    --entrypoint "$python" "$image" /shadow/adapters/server.py "$engine" \
    --scene /shadow/scene --socket /shadow/ipc/bridge.sock --group-socket
