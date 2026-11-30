// ============================================================================
// carry_plan.h — 運搬の経路の形（段の並び）と、運搬・周回の設定 CarryConfig
// ----------------------------------------------------------------------------
// 座標（コース図と同じ、L コース基準）:
//   原点はゲートの格子 G1-1。+x は図の右、+y は図の下、単位 mm。格子は 250mm 間隔。
//   向き（heading）は 0 度が +y（図の下）、90 度が +x（図の右）。ジャイロの yaw と同じで、
//   値が増えるのは左回り。
// 経路は「段（CarryStep）」の並び。各段は目標点・そこでの向き・種類・扱うゲートを持つ。
// 設定の値はここが既定値で、このロボットとコースに合わせた値は carry_config.h で入れる。
// ============================================================================
#ifndef CARRY_PLAN_H
#define CARRY_PLAN_H

struct CarryPoint { double x, y; };
struct CarryGate { CarryPoint a, b; };   // ゲートの2本の支柱

enum class CarryKind {
    TRANSIT,          // 空荷の移動
    CONTACT,          // ゲートの支柱を掴みに行く
    PUSH,             // 掴んだゲートを押して運ぶ
    RELEASE,          // ゲートを離して下がる
    RELEASE_PIVOT,    // 離脱のその場旋回
    LINE_CROSS_FIX,   // 縦の黒線を横切って x を直す
    LINE_MARK_FIX,    // 縦の黒線の上の目印で y を直す
    CIRCLE_APPROACH,  // 周回円の接線の向きへ向く
    CIRCLE_RUN        // 周回
};
struct CarryStep {
    CarryPoint target;   // この段の終わりの車軸の位置
    double heading_deg;  // この段での向き
    CarryKind kind;
    int gate;            // 0 赤 / 1 青 / 2 黄 / -1 なし
    bool reverse, stop;  // 後退で走るか / 段の終わりで止まるか
};
// コース上の通れない区域。軸に平行な四角（L コースの座標）。
struct CarryZone { double x0, y0, x1, y1; };
#define CARRY_KEEPOUT_MAX 4

struct CarryConfig {
    // ======================================================================
    // コースとロボットの寸法
    // ======================================================================
    // ゲートの初期配置（carry_config.h が course_config.h から入れる）
    CarryGate initial[3] = {{{0,500},{250,500}},
                             {{500,750},{500,1000}},
                             {{750,500},{1000,500}}};
    double pitch_mm = 250;               // 格子の間隔
    // 走ってよい範囲。格子(0〜1000)の四方に 251mm。左が広いのはライントレースから入るため。
    double min_x = -800, max_x = 1251, min_y = -251, max_y = 1251;
    // 原点（LAP の青帯の終わり）でのカラーセンサの位置
    CarryPoint entry_sensor = {-747.4,517.1};
    double sensor_forward_mm = 40;       // カラーセンサは車軸の前 40mm
    double body_half_width_mm = 67.5;    // 機体の半幅（全幅 135mm）
    double whole_robot_front_mm = 100;   // 車軸から前端（アームを下げた状態）
    double whole_robot_front_arm_up_mm = 70; // アームを上げたときの前端
    double whole_robot_rear_mm = 110;    // 車軸から後端
    double wheel_tread_mm = 117;         // 輪距（course_config.h の CFG_RALLY_TREAD_MM と同じ）
    double post_radius_mm = 10;          // 支柱の半径
    double post_foot_long_mm = 73;       // 支柱の足の長辺（ゲートを通る向きに沿う）
    double post_foot_short_mm = 20;      // 同 短辺（2本の支柱を結ぶ線に沿う）
    // 支柱は、アームの先ではなく2本の棒の「間」に挟んで押す。
    double contact_forward_mm = 70;      // 車軸から、挟んだ支柱の中心まで
    double arm_gap_mm   = 57;            // アームの棒の間
    double arm_half_width_mm = 40.5;     // アームの棒の外側までの半幅
    double arm_root_mm       = 60;       // ここから前はアームだけ
    // 足（高さ 20mm）との当たりで見る「低い部分」。アームを上げていれば車軸より前は
    // 足をまたげるので、床の近くにあるのはタイヤと車軸より後ろだけ。
    double foot_front_mm = 0;
    double foot_rear_mm  = 110;
    double gate_gap_mm = 122.5;          // 灰色の目印の対応づけで使う、赤を置いたとみなす位置のずれ

    // ======================================================================
    // 経路を作る: ゲートをどう集めるか（carry_layout.cpp / carry_pinwheel.cpp）
    // ======================================================================
    // 経路は PC で焼いた carry_baked_plan.h を読む。false なら実機でその場で解く
    // （数秒止まるうえ、事前に図で確かめられないので、ふだんは true）。
    bool use_baked_plan = true;
    // ---- 1段目: 風車型 ----
    // 当て台（動かさないゲート）の1本の支柱のまわりに、残り2つを風車の羽のように
    // 寄せる形。3つが互いに接し、どのゲートも通る幅が残り、周回円が小さく済む。
    bool   pinwheel_enabled = true;
    double pinwheel_edge_mm = 40;        // 支柱がコースの端からこれだけ離れていること
    double pinwheel_robot_gap_mm = 10;   // 最後の1本を押し込んだ瞬間、機体と他の2本の隙間の下限
    bool   pinwheel_arm_up = true;       // 押し込みはアームを上げた前端（70mm）で判定する
    // 開き角を振る（120度固定の形が全部組めないときだけ。端に寄った配置の逃げ道）
    bool   pinwheel_angle_enabled = true;
    double pinwheel_angle_min_deg = 80;
    double pinwheel_angle_max_deg = 170;
    double pinwheel_angle_step_deg = 5;
    // 運ぶ最中に他のゲートの足から空ける余裕を、組めないときだけ段階的に緩める
    double pinwheel_relax_mm[3] = {40, 30, 18.5};
    int    pinwheel_relax_n = 3;
    // 最初に組めた経路が長すぎるときは、残りの候補も引いてみて短いものを採る
    bool   pinwheel_best_route = true;
    double pinwheel_long_route_mm = 7000;  // これを超えたら探し直す
    double pinwheel_relax_gain_mm = 500;   // 余裕を緩めるなら、これだけ短くなること
    // 当日の上書き（course_config.h の CFG_CARRY_PIN_*）。-1 は自動。
    //   pin_anvil 当て台 / pin_first 先に運ぶゲート / pin_inner 中心側の支柱 / pin_shape 形
    //   pin_grab[k] k本目に掴む支柱（0=押す側 1=相方） / pin_side[k] 構える向き（0=-45度 1=+45度）
    int    pinwheel_pin_anvil = -1;
    int    pinwheel_pin_first = -1;
    int    pinwheel_pin_inner = -1;
    int    pinwheel_pin_shape = -1;
    int    pin_grab[2] = {-1, -1};
    int    pin_side[2] = {-1, -1};
    // ---- 2段目以降: 置き方の探索（風車型が組めないとき） ----
    // 3つが互いに接していること（assembly_contact_mm 以内）と、各ゲートの通る幅
    // （機体 135mm + 片側 18.5mm 以上）でふるいにかけ、評価の安いものから組む。
    bool   assembly_check_enabled = true;
    double assembly_contact_mm = 2;
    bool   assembly_require_all_pairs = true;  // false なら「繋がっていればよい」
    double assembly_opening_mm = 177;
    double assembly_block_perp_mm = 120;  // 通る帯からこれより遠い足は邪魔にならないとみなす
    // 足の当たりは長方形どうしで計算する（false なら中心間 push_touch_mm で代用）
    bool   foot_rect_enabled = true;
    double push_touch_mm = 40;
    double aim_offset_mm = 60;           // 狙う点を支柱から左右へずらす量の最大
    double foot_margin_mm = 10;          // 押すときに足とタイヤの間に残す余裕
    double min_push_mm = 150;            // 負荷の基準を学習するのに要る押しの最短
    // 押している間にゲートが回ってよい角度。回すほど、引きずられる足が横に擦られて重い。
    // まず 45 度で探し、組めない配置だけ段階的に緩める。
    double max_push_rotation_deg = 45;
    bool   wide_rotation_enabled = true;
    double wide_rotation_deg[2] = {60, 90};
    // 1段の押しで開口の幅が足りないときだけ、2段の押しを試す
    bool   two_stage_enabled = true;
    double two_stage_width_mm = 215;     // 1段の幅がこれ未満なら2段を探す
    double two_stage_gain_mm  = 8;       // これ以上広がったときだけ2段を採る
    double two_stage_width_weight = 32;  // 2段の比較では開口幅を加点する
    // 置き方の評価（小さいほど良い）。単位はすべて「経路の mm」に換算する。
    double push_cost_weight = 1.0;       // 押す 1mm を空荷の 1mm の何倍とみなすか
    double clearance_weight  = 16.0;     // 円と足の余裕 1mm の価値
    double pivot_room_weight = 16.0;     // 押し終わりで回れる余地 1mm の価値
    double pivot_room_cap_mm = 260;
    double circle_radius_weight = 24.0;  // 周回円の半径 1mm の損
    double opening_weight = 48.0;        // 開口に残る通れる幅 1mm の価値
    int    layout_attempts = 120;        // 最良の置き方で経路が組めないとき、次に安い解を試す回数

    // ======================================================================
    // 経路を作る: 掴む・押す・離す
    // ======================================================================
    // 掴む: 支柱の手前 precontact_mm から、構えた向きのまままっすぐ寄る。
    double precontact_mm = 230;
    double precontact_max_mm = 400;      // 230mm までで入れない配置だけ、ここまで伸ばす
    double precontact_step_mm = 40;
    double catch_margin_mm = 2;          // 掴みに寄る区間の余裕（相手には寄っていくので小さい）
    // 押す: 直進 → 円弧 → 直進。最後の直進で負荷を学習して当たりを見る。
    double push_radius_mm = 160;
    double push_catch_offset_deg = 0;    // 掴む向きを押す向きからずらす角度（0 で直進から入る）
    double push_min_last_mm = 60;
    double push_min_lead_mm = 30;        // 曲げる前にまっすぐ押す距離の下限
    double push_post_margin_mm = 2;      // 押し・離しの間に、運んでいないゲートの支柱へ残す余裕
    double arm_touch_last_mm = 30;       // 押し終わりの手前この距離なら、アームが触れても許す
    // 風車型の運び。掴んだ姿勢から目標の姿勢へ円弧1本で届かないときは、先に小さい円弧を
    // 足して2本にする。大きい半径ほどゲートが素直についてくるので、大きいほうから試す。
    // 表の先頭 n0 本で一巡してから全部で探し直す（並べ方で選ばれる経路が変わる）。
    double carry_radius_mm[12] = {600, 400, 300, 250, 200, 150,
                                  1000, 800, 500, 170, 130, 120};
    int    carry_radius_n = 12;
    double carry_bend_deg[10] = {15, 30, 45, 60, 75, 5, 10, 20, 90, 105};
    int    carry_bend_n = 10;
    int    carry_radius_n0 = 6;
    int    carry_bend_n0 = 5;
    // 最後の直進の下限。負荷の基準の学習（静定 150ms ＋ 基準 200ms）と、その前に
    // 学習の出力へ落とす距離（auto_load_decel_mm）が入る長さ。
    double carry_min_last_mm = 150;
    // 掴んだら、曲がる前にまずこれだけまっすぐ押す（前後に少しずれても掴めるように）。
    double carry_min_lead_mm = 80;
    // 相方の足のほうへ曲がるときは、先にこれだけまっすぐ押し、半径もゲートの長さ以上にする
    // （小さい半径で相方のほうへ曲がると、相方の足がつっかえる）。反対側へ振る円弧は自由。
    double carry_partner_lead_mm = 80;
    double carry_partner_min_radius_mm = 250;
    // 離す: まっすぐ下がってアームを上げ、その場旋回か円弧で抜ける。
    // その場旋回で抜ける形を先に試す。抜けた向きのまま下がって、その場で回れる所まで出る。
    bool   escape_pivot_enabled = true;
    double escape_pivot_back_mm = 150;
    double escape_pivot_back_step_mm = 50;
    double escape_pivot_back_max_mm = 320;
    bool   escape_pivot_aim = true;      // 抜けたあと、次の行き先へ向ける旋回を足す
    bool   escape_fixed_side = true;     // 円弧で抜けるときは、相方から遠ざかる側の1本だけ引く
    double escape_radius_mm = 60;        // 円弧で抜けるときの半径と角度
    double escape_turn_deg = 40;
    double escape_big_radius_mm = 160;   // 大きく回れる円弧を先に試す
    double escape_big_turn_deg  = 90;
    double escape_back_mm      = 200;    // 円弧のあと、開けた所までまっすぐ下がる量
    double escape_back_step_mm = 50;
    // 抜ける間は、押し終えたゲートの相方の支柱を必ず避ける。相方は引きずりが遅れる
    // ぶん位置がばらつくので、計算上の向きから escape_lag_deg 手前までを居うる範囲とする。
    bool   escape_keep_post = true;
    double escape_post_margin_mm = 10;
    double escape_lag_deg = 40;
    int    escape_lag_steps = 5;
    // 最後のゲートは、抜けた所がそのまま周回円の上（接線の向き）になるように抜ける。
    bool   escape_onto_circle = true;
    double escape_circle_tol_mm = 8;     // 周回円からのずれの許容
    double escape_circle_tol_deg = 6;    // 接線からの向きのずれの許容

    // ======================================================================
    // 経路を作る: 空荷の移動
    // ======================================================================
    // 支柱の足から空ける余裕。まず広い余裕で探し、組めないときだけ段階的に狭める。
    double transit_margin_mm = 50;
    bool   wide_transit_enabled = true;
    double wide_transit_mm[4] = {100, 70, 50, 30};
    int    wide_transit_attempts = 20;   // 広い余裕の段で試す次善解の数
    bool transit_avoid_gate_opening = true;  // 空荷ではゲートの開口をくぐらない
    // 後退はゲートから抜けるときだけ。空荷の移動では使わない（0）。
    double transit_reverse_max_mm = 0;
    bool transit_prefer_forward = true;
    // 前進で折れ点を曲がれないときは、回る場所を進む向きへずらして試す
    double transit_pivot_shift_mm[4] = {60, 120, 180, 240};
    int    transit_pivot_shift_n = 4;
    double transit_turn_cost_mm = 120;   // 回り道で1回曲がるごとの定額の損
    double dj_free_hop_mm = 500;         // 格子の経路探索で、斜めを許す最初と最後の一歩の長さ
    double pivot_margin_mm = 2;          // その場旋回の間に足・支柱から空ける余裕
    double pivot_check_step_deg = 1.0;   // その場旋回の当たりを調べる刻み（経路の点検も同じ）
    // 灰色の目印を踏める格子の線（250mm ごと）を通る経路を好む
    double gray_line_discount = 0.6;     // 格子の線の上の距離は、この割合で数える
    double gray_marker_bonus_mm = 150;   // 目印を1つ踏むごとの価値
    double gray_prefer_min_mm = 400;     // これより長い空荷の区間だけ、格子の経路と比べる
    // コース上の通れない区域（course_config.h の CFG_CARRY_KEEPOUT）
    CarryZone keepout[CARRY_KEEPOUT_MAX] = {};
    int    keepout_n = 0;
    double keepout_margin_mm = 20;

    // ======================================================================
    // 経路を作る・走る: 1本目のあとの位置調整（縦の黒線とその上の目印）
    // ======================================================================
    // 左 = 団子線。色の丸（直径80mm）が y=125/375/625/875 に乗っている。
    // 右 = 右の黒線。青の帯（高さ約100mm）が3本乗っている。
    // 手順: 線の手前へ移動 → 線を横切って x を直す → 線をなぞって目印で y を直す。
    double line_fix_left_x_mm = -150;
    double line_fix_right_x_mm = 1178;
    double line_fix_left_mark_y_mm[4] = {125, 375, 625, 875};
    double line_fix_right_mark_y_mm[3] = {143, 443, 743};
    // 線が引かれている y の範囲（実測の内側に余裕を取る）
    double line_fix_left_y_min_mm = -100, line_fix_left_y_max_mm = 1100;
    double line_fix_right_y_min_mm = 20, line_fix_right_y_max_mm = 1200;
    double line_fix_margin_mm = 2;       // 線へ寄る区間の余裕（格子の端の支柱のそばを通るので小さい）
    double line_fix_approach_mm = 160;   // 線へ寄るときの横の助走（±step で振って行ける所を探す）
    int    line_fix_approach_steps  = 7;
    double line_fix_approach_step_mm = 40;
    double line_fix_approach_min_mm  = 80;
    // 助走点へ向かう移動だけ、余裕をここまで緩めた案も作る。緩めた案には cost を
    // 足すので、往復や大きな旋回を大きく減らせるときだけ選ばれる。0 で無効。
    double line_fix_approach_relax_mm      = 30;
    double line_fix_approach_relax_cost_mm = 100;
    double line_fix_cross_offset_mm = 170;   // 線を横切る所から目印までの距離（上限）
    // 横切ってから目印までの最短。センサは車軸の 40mm 前、丸は直径 80mm なので、
    // 短すぎると横切った時点でセンサがもう丸の上にいる。
    double line_fix_mark_runup_min_mm = 100;
    bool   line_fix_allow_downward = true;   // 目印へ下向きに走る案も作る
    // 1本目を押し終わった高さにいちばん近い目印を1つだけ読む（course_config.h）。
    // false のときは line_fix_pin_mark / line_fix_pin_mark2 と、線の上を続けて走る案を使う。
    bool   line_fix_mark_by_height = false;
    bool   line_fix_chain_marks = true;  // 線に乗ったまま、続く目印も読む案を作る
    int    line_fix_pin_ref  = -1;       // 当日の上書き: 使う線 0=左 1=右
    int    line_fix_pin_mark = -1;       // 同: 線に入る目印
    int    line_fix_pin_mark2 = -1;      // 同: 最後に読む目印
    // 目印のあと、線に乗ったまま、進む向きの最初の格子の行まで出ておく
    bool   line_fix_exit_to_gray_row = true;
    // 線への寄せ方（走る側）
    int right_line_join_power = 40;      // 線へ寄せる出力
    double line_join_search_max_mm = 400;// 線を探して走る距離の上限（超えたら諦めて次の段へ）
    // 黒を line_join_black_confirm 回続けて読んだらその場で止め、見えた縁で x を直してから、
    // 車軸を縁へ載せるぶん（センサの前出し量）だけを距離制御で詰める。
    // 色の丸に乗って横切ったときは、渡り切って幅から中心を出す読み方に落ちる。
    bool   line_join_stop_on_black = true;
    int    line_join_black_confirm = 2;
    int    line_join_creep_power   = 20; // 縁へ詰める最後の出力
    int    line_join_near_power    = 25; // 線の近く（slow_window の内）での出力
    double line_join_slow_window_mm = 90;
    double line_join_creep_decel_mm = 25;// この距離から creep_power まで落とす
    double post_red_edge_offset_mm = 10; // なぞる縁は線の中心からこれだけ右
    // 線をなぞって目印を読む
    int post_red_fix_power = 40;
    double post_red_y_window_mm = 120;
    double post_red_yellow_min_width_mm = 20, post_red_yellow_max_width_mm = 120;
    // 縁が読めている間、自己位置の x を線の縁へ寄せる割合（1周期あたり。0 で無効）
    double line_fix_trace_x_gain = 0.25;
    // 団子線を横切る移動の段では、走りながら x を直す（carry_line_fix.h）
    bool dango_fix_enabled = true;
    double dango_x_mm = -150;            // 団子線の中心
    double dango_window_mm = 120;
    double dango_min_width_mm = 8, dango_max_width_mm = 110;
    int dango_dark_max_reflection = 25, dango_white_min_reflection = 60;
    int dango_confirm_count = 3;

    // ======================================================================
    // 走る: 灰色の目印での位置の補正（carry_rally_fix.h）
    // ======================================================================
    double gray_min_width_mm = 8, gray_max_width_mm = 60;
    double gray_assoc_mm = 100, gray_along_gain = 0.7, gray_along_max_mm = 80;
    double gray_marker_diameter_mm = 45, gray_chord_offset_mm = 3;
    double gray_lat_min_mm = 10, gray_lat_gain = 0.5, gray_lat_max_mm = 15;

    // ======================================================================
    // 走る: 出力と直進の制御
    // ======================================================================
    int initial_return_power = 70;       // 最初の段の出力
    int transit_power = 60, push_power = 50;
    int contact_power = 50;
    // 掴み終わりで止まらずに押しへ入るとき、掴みの出力から押しの出力までこの距離で上げる
    double push_rampup_mm = 120;
    // 止まる段では、最後の approach_decel_mm で approach_ratio 倍まで smoothstep で落とす
    double approach_decel_mm = 120;
    double approach_ratio = 0.5;
    // 空荷の直進（ETラリーと同じ）。立ち上がりの傾きを制限し、操舵の上限を今の速さに比例させる。
    double straight_accel_pct_per_10ms = 8.0;   // 0 で制限なし
    bool   straight_trim_follows_speed = true;

    // ======================================================================
    // 走る: 運ぶ先で止める（負荷で当たりを見る）
    // ======================================================================
    // 押す長さから段付きの出力を作る:
    //   速く押す（押す長さ − decel − learn） → decel で学習の出力へ落とす → learn で基準を学習
    bool placement_load_enabled = false;
    bool placement_load_until_contact = false; // 距離では止めず、当たるまで押す
    int placement_load_power = 40;
    int placement_load_steering_limit = 4;
    double placement_load_window_mm = 70;      // 当たりを受け入れる、目標の手前の範囲（until_contact でないとき）
    double placement_load_extra_limit_mm = 50; // これだけ行き過ぎても当たらなければ失敗
    double auto_load_decel_mm = 60;
    double auto_load_learn_mm = 200;
    int    auto_load_contact_power = 50;
    // 押し終わりで、自己位置を経路の押し終わりの点へ寄せる。支柱は車軸の前に固定されて
    // いるので、このずれは機体から見たゲートのずれ。寄せれば、機体から見て集めたゲートが
    // 経路どおりの所に来る（周回はこの座標で回る）。向きはジャイロを信じて触らない。
    //   当たって止まったとき … 全部寄せる（ゲートは当て台に突き当たって設計どおりの位置）
    //   当たらずに終わったとき … snap_pose_fraction だけ寄せる（残りは他の2つと分け合う）
    bool   snap_pose_after_push = true;
    double snap_pose_fraction = 0.5;

    // ======================================================================
    // 走る: 離す
    // ======================================================================
    int release_power = 30, release_wheel_limit = 45;
    double release_before_arm_mm = 50;   // 下がりながらアームを上げきるまでの距離
    int release_ramp_ms = 300;
    double release_extra_limit_mm = 40;  // 離す段が行き過ぎたら、そこで止めて次へ（失敗にしない）
    int release_step_timeout_ms = 4000;  // 離す1段にかけてよい時間
    double release_steer_limit = 10;     // 離す間の操舵の上限（0 で無制限）
    // 離脱のその場旋回（専用の制御。carry_turn の先行角の補正は使わない）
    //   出力 = KP × 残り角 [度] を下限〜上限に収める。判定窓に入るか時間が来たら次へ。
    int    release_pivot_timeout_ms = 8000;
    double release_pivot_tol_deg   = 1.5;
    int    release_pivot_power     = 60;
    int    release_pivot_power_min = 40;
    double release_pivot_kp        = 2.5;
    int    release_pivot_settle_ms = 30; // 止めてから hold で静止させる時間
    // 離脱のあとの移動で、行き先がこれより近ければその段を飛ばす（向きが雑音になるため）
    double transit_skip_mm = 20;

    // ======================================================================
    // 走る: アーム（モーターの回転角 [度]。一番下げた位置が 0）
    // ======================================================================
    int arm_carry_raise_deg = 30;        // 掴んでから押し終わるまで
    int arm_raise_deg = 170, arm_up_power = 45, arm_down_power = 55;
    int arm_timeout_ms = 3000;

    // ======================================================================
    // 周回（circle_run.cpp）
    // ======================================================================
    // 周回円の半径の選び方。内側の支柱は互いに支え合っていて逃げないので、当たると
    // 止まる。外側は腕の先なので擦ってもゲートが逃げる。そこで外側の余裕を
    // circle_outer_margin_mm まで削って、内側の余裕が最大になる半径を選ぶ。
    bool   circle_radius_safest = true;  // false なら通れる最小の半径（周回数優先）
    double circle_margin_mm = 18.5;      // 周回でくぐるときの余裕（内側）
    double circle_outer_margin_mm = 15;  // 同 外側
    double circle_radius_min_mm = 100;
    double circle_radius_max_mm = 260;
    double circle_radius_mm = 170;       // 経路が半径を決めないときの値
    // 周回円へ入る点の選び方。72 の候補を安い順に試し、最初に通った経路が長いときだけ
    // 残りの候補も引いて、いちばん短いものを採る。
    bool   circle_entry_shortest = true;
    double circle_entry_search_mm = 300;
    double circle_runup_mm      = 0;     // 接線の向きに助走して入る長さ（0 = 助走しない）
    double circle_runup_step_mm = 40;
    double circle_exit_mm = 350;         // 入口の接線の先に、これだけ空いていること
    // 入るときの許容。円周に沿ったずれは同じ円を回るだけなので問わない。
    double circle_entry_radial_mm  = 25;
    double circle_entry_heading_deg = 5;
    // 車輪の速さ。外輪だけが頭打ちになると内外の比が崩れるので、上限を超えるときは
    // 比を保ったまま両方下げる。
    int circle_outer_speed_dps = 800;
    int circle_max_wheel_dps = 720;
    // 走り出しは両輪とも速度指令、そのあと外輪を出力固定へ移す（0 なら両輪とも速度指令）
    int    circle_outer_power = 100;
    double circle_start_speed_ms = 800;
    int    circle_handover_power = 80;
    double circle_handover_ms = 300;
    // 内輪は、測った実効輪距から逆算する:
    //   実効輪距 t = (外輪の周速 − 内輪の周速) / 回転の速さ
    //   半径 R にする内輪 = 外輪 × (2R − t)/(2R + t)
    double circle_tread_gain  = 0.3;     // 実効輪距の推定のなじみ具合
    double circle_tread_min_mm = 70;     // 推定値がこの範囲の外なら捨てる
    double circle_tread_max_mm = 250;
    double circle_rate_window_ms = 100;  // 回転の速さを測る窓
    double circle_lead_ms = 120;         // 内輪へ先出しする外輪の加速ぶん
    // 半径方向のずれを1周以内に消すフィードバック。狙う曲率を
    //   κ = 1/R + (ωn² − 1/R²)·ε + 2ζωn·η    （ε 半径方向のずれ、η 離れていく速さ、ωn = gain/R）
    // にする。範囲は [min_ratio/R, max_ratio/R] に収める。
    bool   circle_feedback = true;
    double circle_fb_gain = 1.25;
    double circle_fb_zeta = 1.0;         // 1.0 で行き過ぎなし
    double circle_fb_max_mm = 60;        // フィードバックに使う、半径方向のずれの上限
    double circle_fb_min_ratio = 0.5;
    double circle_fb_max_ratio = 2.0;

    // ======================================================================
    // 走り全体
    // ======================================================================
    // どんな失敗でも走りを打ち切らず、その段を諦めて次へ進む（course_config.h）
    bool   never_stop = false;
    // 動けなくなった段（1.2 秒で 2mm 進まない）を諦めて次へ進む
    bool stall_continue = false;
    // 段の境目で止まらずに次の段へ流す（その場旋回が要るときなどだけ止まる）
    bool flow_between_steps = false;
    // 部分走行（経路の一部だけ走る試験）。-1 で通常走行。
    int    partial_from = -1, partial_to = -1;
};
constexpr int CARRY_MAX_STEPS = 256;
struct CarryPlan {
    CarryStep steps[CARRY_MAX_STEPS];
    int count = 0;
    CarryGate desired[3];                // 集め終わったときのゲートの位置
    CarryPoint circle_center, circle_entry;
    double circle_radius_mm=170, circle_entry_heading_deg=180;
    // 円の中心まわりの角度（図の座標、y は下向き）が増える向きに回るか。
    // true は図で時計回り（右回り）＝ yaw が減る向き。
    bool circle_increasing=false;
    const char* error = nullptr;
};

double carry_distance(CarryPoint a, CarryPoint b);
double carry_segment_distance(CarryPoint p, CarryPoint a, CarryPoint b);
double carry_heading(CarryPoint from, CarryPoint to);
CarryPoint carry_direction(double heading_deg);
CarryPoint carry_add(CarryPoint a, CarryPoint b);
CarryPoint carry_scale(CarryPoint a, double scale);
// 焼いた経路があればそれを読み、なければ自動配置で解く。
bool carry_build_plan(const CarryConfig& config, CarryPoint entry_axle, CarryPlan& plan);
// 焼いた経路（carry_baked_plan.h）をそのまま読む。
bool carry_load_baked_plan(const CarryConfig& config, CarryPlan& plan);
// どのゲート配置でも解く版（carry_layout が解いた置き方から経路を組む）。
bool carry_build_auto_plan(const CarryConfig& config,CarryPoint entry_axle,CarryPlan& plan);
const char* carry_kind_name(CarryKind kind);

#endif
