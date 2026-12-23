#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build
tar -chzf "$PWD/build/duck-r16-workbench.tar.gz" -C ../../build/bring/src \
    LICENSE NOTICE tools/bringup/{app.py,agent.py,index.html} \
    tools/joint_align/{server.py,index.html,model} hardware/original/mjcf/assets
