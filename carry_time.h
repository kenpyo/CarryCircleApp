// ============================================================================
// carry_time.h — 走行時間の上限と、スタート操作の判定
// ============================================================================
#ifndef CARRY_TIME_H
#define CARRY_TIME_H
#include <cstdint>

// 走行時間の上限（競技の制限時間 120 秒）。周回の中では使わない（周回は止めるまで続ける）。
constexpr uint64_t CARRY_RUN_LIMIT_US=120000000;

// フォースセンサーの押し・離しを判定する。6回続けて同じ値なら確定。
// 時間は「押した瞬間」から数え、動き出すのは「離した瞬間」。
class CarryStartGate {
    bool previous_=false,pressed_=false;
    int stable_=0;
    uint64_t candidate_us_=0,start_us_=0;
public:
    bool update(bool touched,uint64_t now) {
        if (touched!=previous_) {
            stable_=0;
            if (touched) candidate_us_=now;
        } else if (stable_<6) ++stable_;
        previous_=touched;
        if (stable_<6) return false;
        if (touched && !pressed_) {
            pressed_=true;
            start_us_=candidate_us_;
        }
        return pressed_ && !touched;
    }
    bool started() const { return pressed_; }
    uint64_t start_us() const { return start_us_; }
};
#endif
