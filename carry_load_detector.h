// ============================================================================
// carry_load_detector.h — ゲートが当て台に当たったことを、車輪の負荷で見つける
// ----------------------------------------------------------------------------
// 1) WARMUP   … 出力を変えた直後の揺れが収まるまで待つ（WARMUP_US）
// 2) BASELINE … 一定の出力で押している間の、速さと負荷（トルク）の平均を取る
//                （BASELINE_US。ばらつきが大きければ取り直す）
// 3) ARMED    … 当たりを見る。次のどちらかが続いたら CONTACT。
//      ・同じ車輪で「速さが基準の SPEED_RATIO 倍以下」かつ「負荷が基準 +LOAD_RISE_MNM
//        か LOAD_RATIO 倍の大きいほう以上」が CONFIRM_US 続く
//      ・（呼ぶ側が許したとき）負荷だけが上がった状態が MOVING_CONTACT_CONFIRM_US 続く。
//        動くゲートは、車輪が遅くならないまま抵抗だけ増えることがあるため。
// 速さ・負荷は FILTER_US の一次遅れでならす。サンプルの間が空いたら基準を取り直す。
// しきい値を下げると敏感になり、当たる前に止まりやすくなる。接触してから止まる
// までの距離を縮めたいときは、しきい値より先に最後の出力を下げる。ただし出力を
// 下げると速さの判定も通りやすくなり、やはり敏感側に動く。
// ============================================================================
#ifndef CARRY_LOAD_DETECTOR_H
#define CARRY_LOAD_DETECTOR_H
#include <cstdint>
#include <cmath>

namespace carry_load {
constexpr uint64_t POLL_US=10000, WARMUP_US=150000, BASELINE_US=200000;
constexpr uint64_t BASELINE_DEADLINE_US=1000000, MAX_SAMPLE_GAP_US=100000;
constexpr uint64_t CONFIRM_US=30000;
constexpr uint64_t MOVING_CONTACT_CONFIRM_US=40000;
constexpr int MIN_BASELINE_SAMPLES=10; // 計測とログの間隔（12〜20ms）を見込んで、200ms で10回
constexpr double FILTER_US=10000, MIN_BASE_SPEED_DPS=80, BASE_SPEED_CV_MAX=0.15;
// +6mNm / 1.15倍 ではこの機体には敏感すぎ、当たる前に止まった。
constexpr double SPEED_RATIO=0.75, LOAD_RISE_MNM=7, LOAD_RATIO=1.20;
constexpr double BASE_LOAD_CV_MAX=0.15, BASE_LOAD_STD_MIN_MNM=3;
enum class Phase { WARMUP,BASELINE,ARMED,CONTACT,FAILED };
struct Reading {
    double left_speed,right_speed,left_load,right_load;
};

class Detector {
    bool have_sample=false,collecting=false,candidate_active=false;
    uint64_t previous=0,baseline_start=0,candidate_start=0;
    bool moving_active=false;
    uint64_t moving_start=0;
    unsigned moving_mask=0;
    double speed_sum[2]={},speed_square[2]={},load_sum[2]={},load_square[2]={};
    int baseline_samples=0;
    void reset_baseline() {
        collecting=false; baseline_samples=0;
        for (int i=0;i<2;++i) speed_sum[i]=speed_square[i]=load_sum[i]=load_square[i]=0;
    }
public:
    Phase phase=Phase::WARMUP;
    double speed[2]={},load[2]={},base_speed[2]={},base_load[2]={};
    bool candidate=false;
    bool load_only_contact=false;
    unsigned hit_mask=0;

    void update(uint64_t elapsed,Reading r,bool allow_moving_contact=false,bool require_stable_load=false) {
        if (phase==Phase::CONTACT || phase==Phase::FAILED) return;
        if (!std::isfinite(r.left_speed) || !std::isfinite(r.right_speed) ||
            !std::isfinite(r.left_load) || !std::isfinite(r.right_load) ||
            (have_sample && elapsed<=previous)) { phase=Phase::FAILED; return; }
        const uint64_t dt=have_sample ? elapsed-previous : 0;
        const bool gap=have_sample && dt>MAX_SAMPLE_GAP_US;
        const double alpha=!have_sample || gap ? 1 : dt/(FILTER_US+dt);
        const double raw_speed[2]={r.left_speed,r.right_speed};
        const double raw_load[2]={std::fabs(r.left_load),std::fabs(r.right_load)};
        for (int i=0;i<2;++i) {
            speed[i]+=alpha*(raw_speed[i]-speed[i]);
            load[i]+=alpha*(raw_load[i]-load[i]);
        }
        previous=elapsed; have_sample=true;
        if (gap) { candidate_active=false; moving_active=false; reset_baseline(); }
        if (elapsed<WARMUP_US) return;

        if (phase!=Phase::ARMED) {
            phase=Phase::BASELINE;
            if (elapsed>=BASELINE_DEADLINE_US) { phase=Phase::FAILED; return; }
            if (speed[0]<MIN_BASE_SPEED_DPS || speed[1]<MIN_BASE_SPEED_DPS) {
                reset_baseline(); return;
            }
            if (!collecting) { collecting=true; baseline_start=elapsed; }
            ++baseline_samples;
            for (int i=0;i<2;++i) {
                speed_sum[i]+=speed[i]; speed_square[i]+=speed[i]*speed[i];
                load_sum[i]+=load[i];
                load_square[i]+=load[i]*load[i];
            }
            if (elapsed-baseline_start<BASELINE_US) return;
            bool stable=baseline_samples>=MIN_BASELINE_SAMPLES;
            for (int i=0;i<2;++i) {
                base_speed[i]=speed_sum[i]/baseline_samples;
                base_load[i]=load_sum[i]/baseline_samples;
                const double variance=std::fmax(0.0,
                    speed_square[i]/baseline_samples-base_speed[i]*base_speed[i]);
                if (std::sqrt(variance)>BASE_SPEED_CV_MAX*base_speed[i]) stable=false;
                const double load_variance=std::fmax(0.0,
                    load_square[i]/baseline_samples-base_load[i]*base_load[i]);
                if (require_stable_load && std::sqrt(load_variance)>
                    std::fmax(BASE_LOAD_STD_MIN_MNM,BASE_LOAD_CV_MAX*base_load[i])) stable=false;
            }
            if (stable) phase=Phase::ARMED;
            else reset_baseline();
            return;
        }

        unsigned mask=0,load_mask=0;
        for (int i=0;i<2;++i) {
            const double threshold=std::fmax(base_load[i]+LOAD_RISE_MNM,base_load[i]*LOAD_RATIO);
            // ならした値だけでなく生の値も高いこと（一瞬の山がならしで長引かないように）。
            if (load[i]>=threshold && raw_load[i]>=threshold) load_mask|=1u<<i;
            if (speed[i]<=base_speed[i]*SPEED_RATIO && load[i]>=threshold) mask|=1u<<i;
        }
        // 負荷だけの判定（呼ぶ側が、運ぶ先の手前で許したときだけ）。
        if (!allow_moving_contact || load_mask==0) {
            moving_active=false;
        } else {
            if (!moving_active || (moving_mask&load_mask)==0) {
                moving_active=true; moving_start=elapsed; moving_mask=load_mask;
            } else moving_mask&=load_mask;
            if (elapsed-moving_start>=MOVING_CONTACT_CONFIRM_US) {
                phase=Phase::CONTACT; hit_mask=moving_mask; load_only_contact=true;
                return;
            }
        }
        candidate=mask!=0;
        if (!candidate) { candidate_active=false; hit_mask=0; return; }
        // 同じ車輪が続けて満たすこと。左右が交互に乱れるだけでは当たりにしない。
        if (!candidate_active || (hit_mask&mask)==0) {
            candidate_active=true; candidate_start=elapsed; hit_mask=mask;
        } else hit_mask&=mask;
        if (elapsed-candidate_start>=CONFIRM_US) phase=Phase::CONTACT;
    }
};
}
#endif
