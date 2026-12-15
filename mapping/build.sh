#!/usr/bin/env bash
# Build the mapping image, drone-map:dgx (once; 20-40 min, mostly compiling COLMAP).
#
#   ./build.sh                      FROM the UGV's image, ugv:dgx (PyTorch for the GB10 + SAM 3.1)
#   BASE_IMAGE=other:tag ./build.sh FROM another image that has CUDA 13 PyTorch and the sam3 package
#
# The UGV's image must exist first: cd ~/UGV/docker && docker compose build dgx
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
base="${BASE_IMAGE:-ugv:dgx}"
tag="${IMAGE:-drone-map:dgx}"

if ! docker image inspect "$base" >/dev/null 2>&1; then
    echo "The base image $base is not on this computer." >&2
    echo "Build the UGV's image first (cd ~/UGV/docker && docker compose build dgx), or set BASE_IMAGE." >&2
    exit 1
fi
echo "Building $tag FROM $base (COLMAP 4.2.1 with CUDA, gsplat 1.5.3, PyAV). This takes 20-40 minutes."
docker build --build-arg BASE_IMAGE="$base" -t "$tag" -f "$here/Dockerfile" "$here"
echo
docker run --rm --gpus all "$tag" bash -c 'colmap help | head -n 1; python3 -c "import torch, gsplat; print(\"gsplat\", gsplat.__version__, \"on\", torch.cuda.get_device_name(0))"'
echo "Ready: $tag. Next: ./map.sh FLIGHT_YYYYmmdd_HHMMSS.zip"
