#!/bin/bash
set -eu
./next/guard.sh
./next/module.sh 3 0 0 ./pcm.sh python3 -m next.runner "$@"
