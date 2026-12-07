#!/usr/bin/env bash
# Downloads the FR5 (v6) URDF + STL meshes published by Fairino in
# github.com/FAIR-INNOVATION/frcobot_ros2 (fairino_description) into web/model/.
# They carry no license declaration, so they are not committed to this repo (.gitignore);
# without them the web UI draws the robot from simple shapes.
set -euo pipefail
cd "$(dirname "$0")"
BASE=https://raw.githubusercontent.com/FAIR-INNOVATION/frcobot_ros2/main/fairino_description
mkdir -p model
curl -fsSL "$BASE/urdf/fairino5_v6.urdf" -o model/fr5.urdf
for l in base_link shoulder_link upperarm_link forearm_link wrist1_link wrist2_link wrist3_link; do
  curl -fsSL "$BASE/meshes/fairino5_v6/$l.STL" -o "model/$l.STL"
done
ls -la model
