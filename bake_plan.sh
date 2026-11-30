#!/bin/bash
# 運搬の経路を PC で解いて carry_baked_plan.h を作り直す。
# ビルドのたびに Makefile.inc から呼ばれ、作り直しが要るとき（下の SRC のどれかが
# carry_baked_plan.h より新しいとき）だけ動く。強制するときは:  ./bake_plan.sh -f
set -e
cd "$(dirname "$0")"

SRC="tools_bake_plan.cpp carry_layout.cpp carry_layout.h layout_auto_plan.cpp
     carry_pinwheel.cpp carry_pinwheel.h carry_plan.cpp carry_plan.h carry_shape.h
     carry_config.h course_config.h"

need=0
[ "$1" = "-f" ] && need=1
[ -f carry_baked_plan.h ] || need=1
if [ $need -eq 0 ]; then
    for f in $SRC; do
        [ "$f" -nt carry_baked_plan.h ] && { need=1; break; }
    done
fi
[ $need -eq 0 ] && exit 0

out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
# -Werror=switch: 段の種類（CarryKind）を足して switch に書き忘れると、
# 焼いた経路で別の種類に化けるので、ビルドを止める。
g++ -O2 -std=c++17 -Wall -Werror=switch -I. -o "$out/bake" tools_bake_plan.cpp \
    carry_layout.cpp layout_auto_plan.cpp carry_plan.cpp carry_pinwheel.cpp
"$out/bake" > "$out/carry_baked_plan.h"
mv "$out/carry_baked_plan.h" carry_baked_plan.h
echo "[bake_plan] 経路を作り直しました: $(sed -n '3p' carry_baked_plan.h | sed 's|^ \* ||')"
echo "[bake_plan] $(sed -n '4p' carry_baked_plan.h | sed 's|^ \* ||')"
