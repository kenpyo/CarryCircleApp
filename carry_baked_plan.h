/* 自動生成: tools_bake_plan.cpp が書き出したもの。手で編集しない。
 * course_config.h のゲート配置や経路の設定を変えると、ビルド時に作り直される。
 * ゲート配置: 赤(0,1000)-(250,1000) 青(500,0)-(500,250) 黄(750,0)-(1000,0)
 * 経路長9290mm 段数121 周回半径163.0mm 運搬の余裕18.5mm
 * 集め方: 風車型  当て台=青（動かさない） 先に運ぶ=赤 中心側の支柱=b
 *   別の形にするときは CFG_CARRY_PIN_ANVIL=1 / CFG_CARRY_PIN_FIRST=0 / CFG_CARRY_PIN_INNER=1 を書き換える。
 * 掴み方: 1本目=相方の支柱/-45度  2本目=押す側の支柱/-45度（CFG_CARRY_PIN_GRAB1=1 SIDE1=0 / GRAB2=0 SIDE2=0）
 * 1本目のあとの位置調整: 左の縦線の 1 番目の目印へ下向きに走る
 */
#ifndef CARRY_BAKED_PLAN_H
#define CARRY_BAKED_PLAN_H
#include "carry_plan.h"

#define CARRY_BAKED_PLAN_PRESENT 1

static const CarryGate carry_baked_initial[3] = {
    {{0.0,1000.0},{250.0,1000.0}},
    {{500.0,0.0},{500.0,250.0}},
    {{750.0,0.0},{1000.0,0.0}},
};
static const CarryPoint carry_baked_entry = {-725.0,477.1};
static const CarryGate carry_baked_desired[3] = {
    {{526.9,296.6},{743.4,421.6}},
    {{500.0,250.0},{500.0,0.0}},
    {{473.1,296.6},{256.6,421.6}},
};
static const CarryPoint carry_baked_circle_center = {500.000,281.073};
static const CarryPoint carry_baked_circle_entry  = {339.420,253.088};
static const double carry_baked_circle_radius_mm = 163.0000;
static const double carry_baked_circle_entry_heading_deg = -9.8861;
static const bool carry_baked_circle_increasing = false;
static const int carry_baked_count = 121;
static const CarryStep carry_baked_steps[121] = {
    {{-625.000,750.000},20.1246,CarryKind::TRANSIT,-1,false,true}, //  0 transit
    {{0.000,750.000},90.0000,CarryKind::TRANSIT,-1,false,true}, //  1 transit
    {{37.868,787.868},45.0000,CarryKind::TRANSIT,-1,false,true}, //  2 transit
    {{200.503,950.503},45.0000,CarryKind::CONTACT,0,false,true}, //  3 contact
    {{257.071,1007.071},45.0000,CarryKind::PUSH,0,false,false}, //  4 push
    {{295.663,1042.434},50.0000,CarryKind::PUSH,0,false,false}, //  5 push
    {{337.189,1074.298},55.0000,CarryKind::PUSH,0,false,false}, //  6 push
    {{381.335,1102.422},60.0000,CarryKind::PUSH,0,false,false}, //  7 push
    {{427.764,1126.592},65.0000,CarryKind::PUSH,0,false,false}, //  8 push
    {{476.123,1146.623},70.0000,CarryKind::PUSH,0,false,false}, //  9 push
    {{526.044,1162.362},75.0000,CarryKind::PUSH,0,false,false}, // 10 push
    {{577.146,1173.692},80.0000,CarryKind::PUSH,0,false,false}, // 11 push
    {{629.042,1180.524},85.0000,CarryKind::PUSH,0,false,false}, // 12 push
    {{681.335,1182.807},90.0000,CarryKind::PUSH,0,false,false}, // 13 push
    {{942.233,1182.807},90.0000,CarryKind::PUSH,0,false,false}, // 14 push
    {{968.380,1181.665},95.0000,CarryKind::PUSH,0,false,false}, // 15 push
    {{994.328,1178.249},100.0000,CarryKind::PUSH,0,false,false}, // 16 push
    {{1019.879,1172.585},105.0000,CarryKind::PUSH,0,false,false}, // 17 push
    {{1044.839,1164.715},110.0000,CarryKind::PUSH,0,false,false}, // 18 push
    {{1069.019,1154.699},115.0000,CarryKind::PUSH,0,false,false}, // 19 push
    {{1092.233,1142.615},120.0000,CarryKind::PUSH,0,false,false}, // 20 push
    {{1114.306,1128.553},125.0000,CarryKind::PUSH,0,false,false}, // 21 push
    {{1135.070,1112.620},130.0000,CarryKind::PUSH,0,false,false}, // 22 push
    {{1154.365,1094.939},135.0000,CarryKind::PUSH,0,false,false}, // 23 push
    {{1172.047,1075.643},140.0000,CarryKind::PUSH,0,false,false}, // 24 push
    {{1187.979,1054.880},145.0000,CarryKind::PUSH,0,false,false}, // 25 push
    {{1202.041,1032.807},150.0000,CarryKind::PUSH,0,false,false}, // 26 push
    {{1214.126,1009.592},155.0000,CarryKind::PUSH,0,false,false}, // 27 push
    {{1224.141,985.413},160.0000,CarryKind::PUSH,0,false,false}, // 28 push
    {{1232.011,960.453},165.0000,CarryKind::PUSH,0,false,false}, // 29 push
    {{1237.676,934.901},170.0000,CarryKind::PUSH,0,false,false}, // 30 push
    {{1241.092,908.954},175.0000,CarryKind::PUSH,0,false,false}, // 31 push
    {{1242.233,882.807},180.0000,CarryKind::PUSH,0,false,false}, // 32 push
    {{1241.092,856.660},185.0000,CarryKind::PUSH,0,false,false}, // 33 push
    {{1237.676,830.713},190.0000,CarryKind::PUSH,0,false,false}, // 34 push
    {{1232.011,805.161},195.0000,CarryKind::PUSH,0,false,false}, // 35 push
    {{1224.141,780.201},200.0000,CarryKind::PUSH,0,false,false}, // 36 push
    {{1214.126,756.022},205.0000,CarryKind::PUSH,0,false,false}, // 37 push
    {{1202.041,732.807},210.0000,CarryKind::PUSH,0,false,false}, // 38 push
    {{1187.979,710.734},215.0000,CarryKind::PUSH,0,false,false}, // 39 push
    {{1172.047,689.971},220.0000,CarryKind::PUSH,0,false,false}, // 40 push
    {{1154.365,670.675},225.0000,CarryKind::PUSH,0,false,false}, // 41 push
    {{1135.070,652.994},230.0000,CarryKind::PUSH,0,false,false}, // 42 push
    {{1114.306,637.061},235.0000,CarryKind::PUSH,0,false,false}, // 43 push
    {{1092.233,622.999},240.0000,CarryKind::PUSH,0,false,false}, // 44 push
    {{587.532,331.610},-120.0000,CarryKind::PUSH,0,false,true}, // 45 push
    {{608.317,343.610},-120.0000,CarryKind::RELEASE,0,true,true}, // 46 release
    {{608.317,343.610},150.0000,CarryKind::RELEASE_PIVOT,0,false,true}, // 47 release_pivot
    {{683.317,213.706},150.0000,CarryKind::RELEASE,0,false,true}, // 48 release
    {{683.317,213.706},-90.0000,CarryKind::RELEASE_PIVOT,0,false,true}, // 49 release_pivot
    {{625.000,0.000},-164.7366,CarryKind::TRANSIT,-1,false,true}, // 50 transit
    {{625.000,-125.000},180.0000,CarryKind::TRANSIT,-1,false,true}, // 51 transit
    {{250.000,-125.000},-90.0000,CarryKind::TRANSIT,-1,false,true}, // 52 transit
    {{10.000,250.000},-32.6192,CarryKind::TRANSIT,-1,false,true}, // 53 transit
    {{-150.000,250.000},-90.0000,CarryKind::LINE_CROSS_FIX,-1,false,true}, // 54 vertical_line_cross_x_fix
    {{-150.000,375.000},0.0000,CarryKind::LINE_MARK_FIX,-1,false,true}, // 55 line_mark_y_fix
    {{-150.000,500.000},0.0000,CarryKind::TRANSIT,-1,false,true}, // 56 transit
    {{250.000,625.000},72.6460,CarryKind::TRANSIT,-1,false,true}, // 57 transit
    {{750.000,625.000},90.0000,CarryKind::TRANSIT,-1,false,true}, // 58 transit
    {{962.132,212.132},152.8058,CarryKind::TRANSIT,-1,false,true}, // 59 transit
    {{799.497,49.497},-135.0000,CarryKind::CONTACT,2,false,true}, // 60 contact
    {{742.929,-7.071},-135.0000,CarryKind::PUSH,2,false,false}, // 61 push
    {{704.337,-42.434},-130.0000,CarryKind::PUSH,2,false,false}, // 62 push
    {{662.811,-74.298},-125.0000,CarryKind::PUSH,2,false,false}, // 63 push
    {{618.665,-102.422},-120.0000,CarryKind::PUSH,2,false,false}, // 64 push
    {{572.236,-126.592},-115.0000,CarryKind::PUSH,2,false,false}, // 65 push
    {{523.877,-146.623},-110.0000,CarryKind::PUSH,2,false,false}, // 66 push
    {{473.956,-162.362},-105.0000,CarryKind::PUSH,2,false,false}, // 67 push
    {{422.854,-173.692},-100.0000,CarryKind::PUSH,2,false,false}, // 68 push
    {{370.958,-180.524},-95.0000,CarryKind::PUSH,2,false,false}, // 69 push
    {{318.665,-182.807},-90.0000,CarryKind::PUSH,2,false,false}, // 70 push
    {{266.371,-180.524},-85.0000,CarryKind::PUSH,2,false,false}, // 71 push
    {{214.476,-173.692},-80.0000,CarryKind::PUSH,2,false,false}, // 72 push
    {{163.373,-162.362},-75.0000,CarryKind::PUSH,2,false,false}, // 73 push
    {{113.453,-146.623},-70.0000,CarryKind::PUSH,2,false,false}, // 74 push
    {{65.094,-126.592},-65.0000,CarryKind::PUSH,2,false,false}, // 75 push
    {{18.665,-102.422},-60.0000,CarryKind::PUSH,2,false,false}, // 76 push
    {{-25.481,-74.298},-55.0000,CarryKind::PUSH,2,false,false}, // 77 push
    {{-67.008,-42.434},-50.0000,CarryKind::PUSH,2,false,false}, // 78 push
    {{-105.599,-7.071},-45.0000,CarryKind::PUSH,2,false,false}, // 79 push
    {{-271.868,159.197},-45.0000,CarryKind::PUSH,2,false,false}, // 80 push
    {{-286.602,175.277},-40.0000,CarryKind::PUSH,2,false,false}, // 81 push
    {{-299.879,192.580},-35.0000,CarryKind::PUSH,2,false,false}, // 82 push
    {{-311.597,210.974},-30.0000,CarryKind::PUSH,2,false,false}, // 83 push
    {{-321.668,230.320},-25.0000,CarryKind::PUSH,2,false,false}, // 84 push
    {{-330.014,250.469},-20.0000,CarryKind::PUSH,2,false,false}, // 85 push
    {{-336.572,271.269},-15.0000,CarryKind::PUSH,2,false,false}, // 86 push
    {{-341.293,292.562},-10.0000,CarryKind::PUSH,2,false,false}, // 87 push
    {{-344.140,314.185},-5.0000,CarryKind::PUSH,2,false,false}, // 88 push
    {{-345.091,335.974},0.0000,CarryKind::PUSH,2,false,false}, // 89 push
    {{-344.140,357.763},5.0000,CarryKind::PUSH,2,false,false}, // 90 push
    {{-341.293,379.386},10.0000,CarryKind::PUSH,2,false,false}, // 91 push
    {{-336.572,400.679},15.0000,CarryKind::PUSH,2,false,false}, // 92 push
    {{-330.014,421.479},20.0000,CarryKind::PUSH,2,false,false}, // 93 push
    {{-321.668,441.629},25.0000,CarryKind::PUSH,2,false,false}, // 94 push
    {{-311.597,460.974},30.0000,CarryKind::PUSH,2,false,false}, // 95 push
    {{-299.879,479.368},35.0000,CarryKind::PUSH,2,false,false}, // 96 push
    {{-286.602,496.671},40.0000,CarryKind::PUSH,2,false,false}, // 97 push
    {{-271.868,512.751},45.0000,CarryKind::PUSH,2,false,false}, // 98 push
    {{-255.788,527.485},50.0000,CarryKind::PUSH,2,false,false}, // 99 push
    {{-238.485,540.762},55.0000,CarryKind::PUSH,2,false,false}, // 100 push
    {{-220.091,552.480},60.0000,CarryKind::PUSH,2,false,false}, // 101 push
    {{-200.746,562.551},65.0000,CarryKind::PUSH,2,false,false}, // 102 push
    {{-180.596,570.897},70.0000,CarryKind::PUSH,2,false,false}, // 103 push
    {{-159.796,577.456},75.0000,CarryKind::PUSH,2,false,false}, // 104 push
    {{-138.503,582.176},80.0000,CarryKind::PUSH,2,false,false}, // 105 push
    {{-116.880,585.023},85.0000,CarryKind::PUSH,2,false,false}, // 106 push
    {{-95.091,585.974},90.0000,CarryKind::PUSH,2,false,false}, // 107 push
    {{-73.302,585.023},95.0000,CarryKind::PUSH,2,false,false}, // 108 push
    {{-51.679,582.176},100.0000,CarryKind::PUSH,2,false,false}, // 109 push
    {{-30.386,577.456},105.0000,CarryKind::PUSH,2,false,false}, // 110 push
    {{-9.586,570.897},110.0000,CarryKind::PUSH,2,false,false}, // 111 push
    {{10.564,562.551},115.0000,CarryKind::PUSH,2,false,false}, // 112 push
    {{29.909,552.480},120.0000,CarryKind::PUSH,2,false,false}, // 113 push
    {{412.468,331.610},120.0000,CarryKind::PUSH,2,false,true}, // 114 push
    {{391.683,343.610},120.0000,CarryKind::RELEASE,2,true,true}, // 115 release
    {{391.683,343.610},-150.0000,CarryKind::RELEASE_PIVOT,2,false,true}, // 116 release_pivot
    {{339.420,253.088},-150.0000,CarryKind::RELEASE,2,false,true}, // 117 release
    {{339.420,253.088},-9.8861,CarryKind::RELEASE_PIVOT,2,false,true}, // 118 release_pivot
    {{339.420,253.088},-9.8861,CarryKind::CIRCLE_APPROACH,-1,false,true}, // 119 circle_tangent_approach
    {{339.420,253.088},-9.8861,CarryKind::CIRCLE_RUN,-1,false,true}, // 120 circle_ccw
};
#endif /* CARRY_BAKED_PLAN_H */
