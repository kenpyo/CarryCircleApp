/* ============================================================================
 *  LineTracer.h — LT1 のライントレースの制御定数（10ms 周期）
 * ========================================================================== */
#ifndef LINE_TRACER_H
#define LINE_TRACER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <pbio/port.h>

/* ===== 制御周期 =====
 * lt1_linetrace3.cpp の周期（10msec）と同じにすること。
 * I項の積分、D項の微分はこの値で時間換算している。 */
#define CONTROL_PERIOD_SEC  (0.010F)

/* ===== 輝度設定 =====
 * 走る面の黒と白は genchi.h の GENCHI_BLACK / GENCHI_WHITE（K / W）で設定する。
 *   黒線の真ん中と白の上の反射光を測って書く。白が場所によって違うときは低いほうを書く。
 *
 * 【換算のしくみ】
 *   PIDのゲインや各しきい値（CENTER_ERROR・CURVE_ERROR_START・見失い判定 など）は
 *   全部「黒5/白98」の目盛りで調整してある。面が変わって白と黒の差が縮むと、同じだけ
 *   ずれても誤差が小さく出る（＝ゲインが下がったのと同じ）。そこで読んだ反射光を
 *   この目盛りに換算してから使う。こうすると面が変わっても調整済みの値がそのまま効く。 */
/* 換算後の目盛り（紙のコースで調整したときの黒と白）。触らない */
#define NORM_BLACK         (5)
#define NORM_WHITE         (98)

/* 以下は換算後の値で使う */
#define WHITE_BRIGHTNESS   (NORM_WHITE)
#define BLACK_BRIGHTNESS   (NORM_BLACK)
/* エッジ（黒と白の境目）の目標。黒と白のちょうど中間（51.5）
 * 白側・黒側に同じだけの誤差（約46）が出るので、カーブの左右で効き方がそろう */
#define TARGET_BRIGHTNESS  ((WHITE_BRIGHTNESS + BLACK_BRIGHTNESS) / 2.0F)

/* 走行基準スピード（直線時の最大値。カーブでは自動的に落とす） */
#define BASE_SPEED        (100)

/* カーブでの減速設定
 * SPEED_DROP_RATIO: ステアリング量に応じてどれだけ減速するか(0〜1)
 * MIN_SPEED_RATIO : 急カーブでも最低限これだけの速度比は残す(0〜1) */
#define SPEED_DROP_RATIO  (0.5F)    /* カーブで外へふくらむなら 0.6〜0.7 に上げる */
#define MIN_SPEED_RATIO   (0.45F)   /* 急カーブでも 45% は出す */

/* 加減速制限（1周期あたりのベース速度変化量の上限[%]）
 * 直線確定の瞬間に速度が一気に跳ね上がると、それ自体が外乱になって振れる。
 * 加速はゆっくり、減速は速めにする。 */
#define SPEED_UP_STEP     (5)       /* カーブを抜けたら早く 100 に戻す */
#define SPEED_DOWN_STEP   (10)

/* 直進判定（ヒステリシス付き）
 * |誤差| <= STRAIGHT_ENTER_MARGIN が STRAIGHT_HOLD_COUNT 周期続いたら「直線」確定。
 * 解除は |誤差| > STRAIGHT_EXIT_MARGIN になったとき。
 * 入る値と抜ける値を分けて、直線⇔カーブ判定（＝速度）がバタつかないようにする。 */
#define STRAIGHT_ENTER_MARGIN  (5.0F)
#define STRAIGHT_EXIT_MARGIN   (10.0F)
#define STRAIGHT_HOLD_COUNT    (6)   /* 60msec継続で直線確定（10msec周期×6） */

/* 減速量を決めるステアリングの平均のかけ具合（1.0で平均なし）
 * 0.1 で約0.1秒分をならす。カーブ中に速度がステアリングの細かい上下に振り回されないようにする。 */
#define SPEED_STEER_ALPHA         (0.1F)

/* エッジ設定 */
#define LEFT_EDGE         (1)
#define RIGHT_EDGE        (-1)

/* ===== PIDゲイン（10msec周期） =====
 *   steering = KP×誤差 + KI×∫誤差dt + KD×(誤差の変化量/周期)
 *
 * KP: 誤差1あたりのステアリング量。
 * KI: 誤差10が1秒続くと KI×10 のステアリングになる（単位: 1/秒）。
 * KD: 誤差の変化速度（誤差/秒）あたりのステアリング量（単位: 秒）。
 *
 * 【チューニングの基本手順】
 *   1) KI = KD = 0 にして KP だけを上げていき、蛇行し始める直前の値(Ku)を探す
 *   2) 実際に使う KP は Ku の 50〜60% 程度にする
 *   3) KD を少しずつ入れて、カーブでの揺り戻しを抑える
 *   4) KI を少しずつ入れて、直線でラインの片側に寄り続けるのを消す
 */
#define KP  (0.4F)
#define KI  (0.2F)
#define KD  (0.015F)   /* カーブを抜けた後の揺れを早く収める。大きすぎると直線でかくつく */

/* ===== 中心付近のゲイン（誤差が小さいときだけ弱くするP） =====
 * エッジ付近は数mm横にずれるだけで反射光が大きく変わるため、
 * 中心付近では実質のゲインが高くなり、直線で細かく左右に振れやすい。
 * そこで |誤差| <= CENTER_ERROR の範囲だけ傾きを KP_CENTER に下げる。
 * それより外側は KP の傾きで増えるので、カーブで出せるステアリングはほぼ変わらない。
 * KP_CENTER = KP にすると、この切り替えが無いのと同じ。 */
#define CENTER_ERROR      (12.0F)
#define KP_CENTER         (0.35F)

/* ===== カーブ用ゲイン（誤差が大きいときだけ効く追加のP） =====
 * 速度100のままカーブを曲がるには大きなステアリングが必要だが、
 * KP を上げると直線（誤差が小さい領域）で振れてしまう。
 * そこで |誤差| が CURVE_ERROR_START を超えた分にだけ KP_CURVE を追加でかける。
 *   |誤差| <= CURVE_ERROR_START : P = KP × 誤差              （直線用：穏やか）
 *   |誤差| >  CURVE_ERROR_START : P = KP × 誤差 + KP_CURVE × 超えた分（カーブ用：強い）
 * 例) KP_CENTER=0.3(〜誤差8), KP=0.5, KP_CURVE=0.3, START=25 のとき
 *     誤差5 → 1.5,  誤差8 → 2.4,  誤差25 → 10.9,  誤差35 → 18.9,  誤差45 → 26.9
 * エッジ付近は少し横にずれるだけで反射光が大きく変わるため、START が小さいと
 * 直線の小さな揺れでもカーブ用ゲインが効いてかくつく。直線で出る誤差より上に置くこと。
 * KP_CURVE = 0 にすると、この追加が無いのと同じ（Pのみ）。 */
#define CURVE_ERROR_START (25.0F)
#define KP_CURVE          (0.5F)

/* ===== カーブ判定（誤差の平均で判定する） =====
 * 直線の揺れ：誤差が＋と－を0.1秒おきに行き来する → 平均するとほぼ0
 * カーブ    ：誤差が同じ側に出続ける             → 平均しても大きい
 * この「平均した誤差（一次フィルタ）」を使って、
 *   ・KP_CURVE（カーブ用ゲイン）は平均誤差が大きいときだけ効かせる
 *     （直線の揺れで誤差が一瞬25を超えても、カーブ用ゲインが効かない）
 *   ・直線判定（速度100に戻すか）も平均誤差で判定する
 *     （直線の揺れで直線判定が外れて減速する、を防ぐ）
 * CURVE_DETECT_USE     : 0 にすると平均を使わない（今の誤差だけで判定する）
 * CURVE_DETECT_ALPHA   : 平均のかけ具合。0.05 で約0.2秒分をならす（揺れ1周期ぶん）
 * CURVE_LPF_START/FULL : 平均誤差がSTARTでカーブ用ゲイン0%、FULLで100%
 * CURVE_FORCE_ERROR    : 今の誤差がこれ以上（ラインから外れかけ）なら、平均に関係なく100%
 *                        （平均は遅れるので、カーブ入口で膨らまないための保険） */
#define CURVE_DETECT_USE     (1)
#define CURVE_DETECT_ALPHA   (0.05F)
#define CURVE_LPF_START      (5.0F)
#define CURVE_LPF_FULL       (15.0F)
#define CURVE_FORCE_ERROR    (44.0F)   /* 直線の揺れでは届かない値にする */

/* D項の誤差変化量にかける一次フィルタの重み（1.0でフィルタなし）
 * P項には遅れを入れないよう、反射光そのものにはフィルタをかけない。 */
#define D_FILTER_ALPHA    (0.7F)

/* ===== I項の暴走対策 =====
 * I_ACTIVE_ERROR : |誤差| がこれ以下のときだけ積分する。
 *                  カーブ中の大きな誤差を溜め込むと、カーブを抜けた後の直線で
 *                  逆側に大きく振れるため（I項が使いにくい一番の原因）。
 * I_STEER_LIMIT  : I項が出せるステアリング量の上限。 */
#define I_ACTIVE_ERROR    (15.0F)
#define I_STEER_LIMIT     (5.0F)   /* 大きいと、カーブで溜まったI項がカーブのあとも残って機体を振る */

/* ===== ライン見失い対策 =====
 * 反射光が「白」の状態が続いたらラインを見失ったとみなし、
 * 直前のステアリングを保持して復帰を試みる。
 * LOST_REF_MARGIN    : WHITE_BRIGHTNESS からどれだけ以内なら白とみなすか（98-5=93以上）
 * LOST_CONFIRM_COUNT : 白が何周期続いたら見失いと確定するか（30msec）
 * LOST_HOLD_MAX_COUNT: 何周期まで直前のステアリングを保持し続けるか（200msec）
 *                       （それ以上は通常のPID計算に戻す＝フェイルセーフ） */
#define LOST_REF_MARGIN      (5)
#define LOST_CONFIRM_COUNT   (3)
#define LOST_HOLD_MAX_COUNT  (20)

/* ===== 青（ゴール等）検知のHSVしきい値 =====
 * 生のHSV（pup_color_sensor_hsv）で判定する。H:0〜359, S:0〜100, V:0〜100
 * 必ず実測して決めること
 *   カラーチェックアプリで、センサーを「青ラインの左側の境界」（走るときと同じ位置）に置き、
 *   HU（色相÷10）・SA（彩度）・VA（明度）を読む。ついでに白・黒の境界でも読んでおく。
 *     BLUE_HUE_MIN/MAX    : 青の境界で読んだ色相の ±20 くらい
 *     BLUE_SATURATION_MIN : 青の境界で読んだ彩度の 6割くらい
 *                           （白黒の境界の彩度より十分大きいこと。黒と白の混ざりは彩度が低い）
 *     BLUE_VALUE_MIN      : 青の境界で読んだ明度の 半分くらい
 * 境界では白が混ざって彩度が下がるので、低めにしてある。 */
#define BLUE_HUE_MIN         (190)
#define BLUE_HUE_MAX         (260)
#define BLUE_SATURATION_MIN  (30)
#define BLUE_VALUE_MIN       (15)

/* 青検知の回数：見えたら+1、見えなかったら-1（0で止める）で数え、これに達したら停止。
 * 10msec周期なので 8 = 差し引き80msec分。
 * 青を通り過ぎてしまう → 下げる ／ 青以外で止まってしまう → 上げる */
#define BLUE_DETECT_COUNT    (8)

/* このヘッダは数字の設定だけ。走行制御の実装は lt1_linetrace3.cpp にある。 */

#ifdef __cplusplus
}
#endif

#endif /* LINE_TRACER_H */