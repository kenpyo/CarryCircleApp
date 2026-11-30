// ============================================================================
// carry_pinwheel.h — ゲートを「風車型」に集めるときの目標配置
// ----------------------------------------------------------------------------
// 集め方の仕様。
//
// 【評価基準】（優先順）
//   ① 3つが互いに接していること      … 絶対条件。負荷検知で押して止めるため。
//   ② 各ゲートの通過部分が他ゲートの足で埋まらないこと … 周回の安定性のため。
//      必要幅 = 機体140mm + 片側18.5mm = 177mm（開口の実幅は 250-20=230mm）
//   ③ 周回円の半径が小さいこと        … 周回速度を上げて回数を稼ぐため。
//   ④ 経路長が短いこと                … 集めに時間を使うと周回数が減るため。
//
// 【制約】動かしてよいゲートは2つまで。1つは必ず当て台として固定する。
//
// 【風車型】3本を中心から120°ずつ放射させ、内側の支柱を中心から
//   pinwheel_rho_mm に置くと、内側の足どうしが接する。
//   ・足の長辺はゲート軸と直角なので、120°に開くと互いの通過帯から外れる。
//     → ②を満たし、3本とも開口230mmが丸ごと空く（T字型だと16mmずつ削られる）
//   ・周回円はゲート配置によらず一定（測定 145mm）。T字型は150mm。
//   ・最後の押し込みで機体と他2本の隙間も一定（測定 40mm台）。
//
// 【置き方は12通り】当て台の棒がそのまま1本の腕になるので、中心も向きも
//   当て台で決まる。 当て台3 × そのどちらの支柱を内側にするか2 × 残り2本の
//   腕の割り当て2 = 12。標本305配置のうち299配置でどれかが成立する
//   （残り6もコース端8mmまで許せば置ける）。
// ============================================================================
#ifndef CARRY_PINWHEEL_H
#define CARRY_PINWHEEL_H

#include "carry_plan.h"
#include "carry_layout.h"

struct CarryPinwheelCand {
    int anvil;             // 動かさないゲート 0赤/1青/2黄
    int anvil_inner;       // 当て台のどちらの支柱を中心側にするか 0=a / 1=b
    int move[2];           // 動かすゲート（この順に運ぶ）
    CarryPoint center;     // 風車の中心
    CarryGate target[3];   // 各ゲートの目標。a が内側(中心側)、b が外側。
    double circle_radius_mm;
    CarryPoint circle_center;
    double robot_gap_mm;   // 最後の押し込みで機体と他2本の間に残る隙間
    double edge_mm;        // 一番コース端に近い支柱の、端までの距離
    double push_mm[2];     // 各ゲートの支柱が動く距離（概算＝直線距離）
    bool ok;               // 下の3条件を満たしたか
    const char* reason;    // 満たさなかった理由（満たしたときは nullptr）
};

// 風車型の置き方を列挙する。戻り値は候補の数（当て台3×内側2×割り当て2＝12）。
// 落ちたものも ok=false で返す（なぜ駄目かを見られるように）。
// ok のものを先に、その中では押す距離の合計が小さい順に並べる
// （④の代理。実際の経路長は経路を組むまで出ない）。
#define CARRY_PINWHEEL_MAX 12
int carry_pinwheel_candidates(const CarryConfig& c, CarryPinwheelCand* out);

// 風車の開き角を 120°固定から振った置き方を列挙する。120°の12通りが全部
// 駄目だったとき（コース端に収まらない／経路が組めない）だけ使う。
// 当て台は動かさないので中心は当て台の軸線上に乗り、残り2本の腕の角度と
// 3本ぶんの中心からの距離が自由になる。接触（基準①）は距離を内へ詰めて作る。
// (anvil, 内側の支柱, 割り当て) の12通りごとに、基準を満たすうちで周回円が
// 一番小さいものを1つ選ぶので、戻り値は最大12。周回円の小さい順に並べる。
int carry_pinwheel_var_candidates(const CarryConfig& c, CarryPinwheelCand* out);

// 集め方の基準①②を満たすか。風車型は常に満たすので、2段目（形も探す探索）の
// 解をふるいにかけるために使う。
//   ① 3つが互いに接していること      … 負荷検知で押して止めるので絶対条件
//   ② 各ゲートの通過部分が他ゲートの足で埋まらないこと … 周回の安定性のため
// gap/open に実測値を返す（nullptr 可）。
bool carry_assembly_ok(const CarryConfig& c, const CarryGate* placed,
                       double* worst_contact_mm, double* min_opening_mm);

// 候補1つを CarryLayoutSolution に直す。経路を組むのは layout_auto_plan.cpp。
void carry_pinwheel_solution(const CarryConfig& c, const CarryPinwheelCand& k,
                             CarryLayoutSolution& out);

#endif
