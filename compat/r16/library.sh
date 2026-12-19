#!/bin/bash
set -eu
cd "$(dirname "$0")"
out=$1
shift
mkdir -p "$out"
"${CXX:-g++}" -std=c++17 -Wall -Wextra -Werror -O2 -fPIC -shared "$@" \
    gateway.cpp ../../code/orangepi/io/{pdb,uart}.cpp -o "$out/libduckgateway.so"
