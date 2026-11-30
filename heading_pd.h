// ============================================================================
// heading_pd.h — 向きの PD 制御と、左右の出力への振り分け
// ============================================================================
#ifndef HEADING_PD_H
#define HEADING_PD_H

#include <cmath>

// 目標の向きとの差 [度] から、左右の出力に付ける差を出す。
// 微分は filter_seconds の一次遅れでならし、制御が途切れた直後は使わない。
struct HeadingPd {
    float kp;
    float kd;
    float filter_seconds;
    float correction_limit;
    float previous_error = 0.0F;
    float filtered_rate = 0.0F;
    bool valid = false;

    void reset() {
        previous_error = filtered_rate = 0.0F;
        valid = false;
    }

    float update(float error_deg, float dt_seconds) {
        // 最初の1回と、間が空いた（50ms を超えた）直後は微分を使わない。
        if (valid && dt_seconds > 0.0F && dt_seconds <= 0.05F) {
            const float rate = std::remainder(error_deg - previous_error, 360.0F)
                               / dt_seconds;
            const float alpha = dt_seconds / (filter_seconds + dt_seconds);
            filtered_rate += alpha * (rate - filtered_rate);
        } else {
            filtered_rate = 0.0F;
        }
        previous_error = error_deg;
        valid = true;
        float correction = kp * error_deg + kd * filtered_rate;
        if (correction > correction_limit) correction = correction_limit;
        if (correction < -correction_limit) correction = -correction_limit;
        return correction;
    }
};

struct HeadingPdSpeeds {
    int left;
    int right;
};

// 左右の出力に差を付ける。片輪が ±100 に当たるときは、平均の速さではなく
// 差（操舵）のほうを削る（出力が高いほど曲がれなくなる点に注意）。
inline HeadingPdSpeeds heading_pd_speeds(int left, int right, float correction) {
    int trim = (int)std::lround(correction);
    const int lower = (left - 100 > -100 - right) ? left - 100 : -100 - right;
    const int upper = (left + 100 < 100 - right) ? left + 100 : 100 - right;
    if (trim < lower) trim = lower;
    if (trim > upper) trim = upper;
    return {left - trim, right + trim};
}

#endif
