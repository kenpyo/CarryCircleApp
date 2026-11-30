#!/bin/bash
# ゲート配置を course_config.h に書き込み、運搬の経路を焼き直す。
#   ./set_layout.sh <L|R> 赤列1 赤列2 赤行 青列 青行1 青行2 黄列1 黄列2 黄行
#     例) ./set_layout.sh L 1 2 5 3 1 2 4 5 1
#         → Lコース 赤(1-2,5) 青(3,1-2) 黄(4-5,1)
#   規約のゲート番号（列・行とも1起点）をそのまま書く。
#   コースの選択（CFG_COURSE_IS_L）も指定した側に切り替える。
# 書き込みは  make img=CarryCircleApp  のあと、いつもの手順で行う。
set -e
cd "$(dirname "$0")"
if [ $# -ne 10 ]; then sed -n '2,8p' "$0"; exit 1; fi
case "$1" in L) S=L; IS=true ;; R) S=R; IS=false ;; *) echo "1番目は L か R"; exit 1 ;; esac
shift
for v in "$@"; do [ "$v" -ge 1 ] && [ "$v" -le 5 ] || { echo "列・行は1..5"; exit 1; }; done
set_c() { sed -i -E "s/^(constexpr int CFG_RALLY_${S}_$1 *= *)[0-9]+;/\1$2;/" course_config.h; }
set_c RED_COL1 $1;    set_c RED_COL2 $2;    set_c RED_ROW $3
set_c BLUE_COL $4;    set_c BLUE_ROW1 $5;   set_c BLUE_ROW2 $6
set_c YELLOW_COL1 $7; set_c YELLOW_COL2 $8; set_c YELLOW_ROW $9
sed -i -E "s/^(constexpr bool CFG_COURSE_IS_L = )(true|false);/\1$IS;/" course_config.h
echo "${S}コース: 赤($1-$2,$3) 青($4,$5-$6) 黄($7-$8,$9)"
SECONDS=0
./bake_plan.sh -f
echo "（焼くのに ${SECONDS} 秒）"
