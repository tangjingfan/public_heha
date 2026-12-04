#!/bin/bash
# Download CMU's simulation environments (about 480 MB) into meshes/
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"

url='https://drive.usercontent.google.com/download?id=1V4MWCD3qYLr3RFLLATbqAh_lXKcCU39C&confirm=xxx'

mkdir -p meshes
zip="$(mktemp -p meshes --suffix=.zip)"
trap 'rm -f "$zip"' EXIT
curl -fL "$url" -o "$zip"
unzip -qo "$zip" -d meshes
python3 ply_to_pcd.py meshes/*/preview/pointcloud.ply
