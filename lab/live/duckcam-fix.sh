#!/bin/bash
# 在板端以相机程序所属用户运行。只改双平面数据在单个缓冲区内的边界。
set -eu
cd "$HOME/visiond"
backup=duckcam-pre-a733-lab
case "$1" in
  install)
    test ! -e "$backup"
    mkdir "$backup"
    cp -p duckcam duckcam.c "$backup/"
    tr -d '\r' <duckcam.c >duckcam.lab.c
    patch --batch duckcam.lab.c < /tmp/db-lab/live/duckcam.patch
    gcc -O2 -o duckcam.lab duckcam.lab.c -lAWIspApi -lisp -lisp_ini -lpthread -ldl -lm
    chmod --reference=duckcam duckcam.lab
    chmod --reference=duckcam.c duckcam.lab.c
    mv duckcam.lab.c duckcam.c
    mv duckcam.lab duckcam;;
  restore)
    cp -p "$backup/duckcam.c" .
    cp -p "$backup/duckcam" duckcam.lab
    mv duckcam.lab duckcam;;
  *) exit 2;;
esac
