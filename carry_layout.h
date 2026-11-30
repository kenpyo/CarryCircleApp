// ============================================================================
// carry_layout.h — ゲート配置から「運び方」と「周回の円」を解く
// ----------------------------------------------------------------------------
// 当日に公開されるゲート配置(規約 6.3.1)を course_config.h の
// CFG_RALLY_*_ROW/COL に入れるだけで、経路が出るようにするための層。
//
// 解き方:
//   (1) 3つのうち1つを動かさない「当て台」にする                     … 3通り
//   (2) 残り2つを運ぶ順を決める                                      … 2通り
//   (3) 各ゲートについて、運ぶ支柱と「狙う点」を選ぶ。狙う点は、当て台
//       （と先に置いたゲート）の支柱と、左右へ9段階ずらした点 … 18 / 36通り
//   (4) 押し方は一直線。もう一方の支柱は真後ろに引きずられ、押し終わりには
//       ゲート全体が押した向きに並ぶ。
//       止まる位置は【最初にどれかの足に当たった所】。足は丸ではなく
//         73x20mm の長方形なので、当たる中心間距離は向き次第で 20〜76mm
//         まで変わるし、狙った支柱より先に別のゲートの足に当たることもある。
//       ゲートが回る角度は90度まで(max_push_rotation_deg)。それを超える案は
//         もう一方の支柱が最初から前にいる形で、真後ろへは回り込まない。
//         90度で、引きずられる支柱は 2*250*sin45 = 354mm 横へ動く。
//   (5) 3つの開口を1回ずつ横切る円を引く。開口の中点を出発点に、横切る位置を
//       動かして6つの足との隙間を最大化する（山登り、5つの出発点）。
//       中点を通る円が最善なのは支柱が点のときだけ。足を長方形で見ると、
//         中点固定では 36.7% の配置しか成立しなかった。
//   (6) 成立検査（半径・横切る回数・足までの余裕・押す距離・機体の通り道・
//       足どうしの重なり）
//   (7) 通った中から、push_cost_weight×押す距離 ＋ 空荷の移動距離 が最小のものを採る
//
// 周回の向きは、円の上で赤→青→黄の順に並ぶほうを選ぶ（規約 表5-3）。
// どちらか一方は必ずその順になるので、向きの選択で必ず満たせる。
// ============================================================================
#ifndef CARRY_LAYOUT_H
#define CARRY_LAYOUT_H

#include "carry_plan.h"

// 1つのゲートを押す計画。
struct CarryPushPlan {
    int gate;                 // 0 赤 / 1 青 / 2 黄
    CarryPoint from;          // 運ぶ支柱の初期位置
    CarryPoint other_from;    // もう一方の支柱の初期位置
    CarryPoint target;        // 当てる支柱（当て台か、先に置いたゲートの支柱）
    double heading_deg;       // 押す向き
    double distance_mm;       // 支柱が動く距離
    CarryPoint inner, outer;  // 置いたあとの支柱2本（inner が押したほう）
    // 2段押し。ゲートを【離さずに】途中で向きを変える。
    //   1段目は距離で、2段目は足の接触で止まる。離さないので掴み直しは不要。
    //   「赤と黄の接着点へ真下から青を当てる」ような置き方は、1段の直進では
    //   届かない（左から来る青を、右へ振ってから上へ押し上げる必要がある）。
    bool   two_stage = false;
    CarryPoint mid;               // 1段目の終わりの、押している支柱の位置
    double stage1_heading_deg;    // 1段目の押す向き
    double stage1_mm;             // 1段目の押す距離
    // 風車型。掴み方を「ゲート軸から±45°・内側から」の4候補に固定し、
    //   行き先の違いは掴んだあとの円弧で吸収する。inner/outer が目標姿勢、
    //   heading_deg は使わない（目標の向きは outer→inner から出す）。
    bool pinwheel = false;
};

struct CarryLayoutSolution {
    bool ok = false;
    const char* error = "not solved";
    int anvil = 2;                       // 動かさないゲート
    CarryPushPlan push[2];               // 押す順
    CarryGate placed[3];                 // 最終配置（index = gate）
    CarryPoint circle_center = {0, 0};
    double circle_radius_mm = 0;
    bool circle_increasing = true;       // 円の中心まわりの角度が増える向きに回る
    CarryPoint crossing[3];              // 各ゲートの開口を横切る点
    double clearance_mm = 0;             // 支柱までの最小余裕（開口の上と円の上の両方）
    double total_push_mm = 0;
    double total_travel_mm = 0;   // 押す距離＋空荷の移動の見積り
};

// c.initial[3] の配置を解く。解けたら out.ok が true。
// entry はライントレースが止まった車軸位置。移動距離の見積りに使う。
bool carry_solve_layout(const CarryConfig& c, CarryPoint entry, CarryLayoutSolution& out);
// 同じだが、コスト(total_travel_mm)が cost_floor より高いものの中での最良を返す。
// 経路が組めなかった解を捨てて、次に安い解を試すために使う。
bool carry_solve_layout_above(const CarryConfig& c, CarryPoint entry, double cost_floor,
                              CarryLayoutSolution& out);
// 診断用。直前に組んだ経路が2段押しを使ったか。
double carry_plan_transit_margin_mm(void);
int    carry_plan_pinwheel_shape(void); // 0=開き角120度固定 1=角度可変
int    carry_plan_grab_post(int k);     // k本目に掴んだ支柱 0=押す側 1=相方
int    carry_plan_grab_side(int k);     // 掴む向きのずらし 0=-45度 1=+45度
int    carry_plan_line_fix_ref(void);   // 位置補正の縦線 0=左 1=右
int    carry_plan_line_fix_mark(void);  // その線の何番目の目印か（0起点）
bool   carry_plan_line_fix_down(void); // 目印へ下向き(0度)に走るか
int    carry_plan_pinwheel_anvil(void); // 選ばれた当て台 0赤/1青/2黄（-1=風車型でない）
int    carry_plan_pinwheel_first(void); // 先に運んだゲート 0赤/1青/2黄
int    carry_plan_pinwheel_inner(void); // 当て台の中心側の支柱 0=a/1=b
bool   carry_plan_used_pinwheel(void);     // 風車型（1段目）で組めたか
// 段ごとの失敗理由（0=風車型 1=全部の組が接触 2=繋がっていればよい）。無ければ nullptr
bool   carry_plan_assembly_linked_only(void); // 3段目（接触を「繋がり」まで緩めた）で組めたか

// 解けなかった理由を数える（ホストで配置を総なめするときに使う）。
struct CarrySolveCounters {
    int tried, bad_push, bad_catch, no_circle, bad_radius, bad_cross,
        bad_clearance, bad_order, accepted;
    double best_clearance;   // 余裕で落ちたときの最良値（診断用）
    double best_radius;
};

#endif // CARRY_LAYOUT_H
