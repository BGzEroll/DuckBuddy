#!/bin/bash
# source from compat/policy
export CARGO_TARGET_DIR="$PWD/build"
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER=aarch64-linux-gnu-gcc
