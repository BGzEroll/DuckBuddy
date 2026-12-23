#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build/stage
cp ../policy/{mapping.toml,models.sha256} ../policy/build/walk-hd1910.toml build/stage/
cp -r ../policy/build/policies build/stage/
cp calibration_store.py start.sh status.py gateway_bus.py inspect_board.py console_ro.py apps.sh duck-r16-{replay,ro}.service ../../build/bring/aarch64-unknown-linux-gnu/robotd build/stage/
python3 - <<'PY'
import json,tarfile
with tarfile.open("../../docs/measurements/policy/raw.tar.xz") as tf:
    meta=json.load(tf.extractfile("sync0/meta.json"))
    with open("build/stage/model.json","w") as f:
        json.dump(dict(home=meta["home"],joint_limits=meta["author_limits"],zero="author q=0, not Home"),f)
PY
cp install.sh imu_check.py build/stage/
cd build/stage
tar czf ../duck-r16-ro-arm64.tar.gz robotd calibration_store.py gateway_bus.py inspect_board.py status.py console_ro.py imu_check.py ./*.sh duck-r16-*.service policies model.json models.sha256 mapping.toml walk-hd1910.toml
