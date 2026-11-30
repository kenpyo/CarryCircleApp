// ============================================================================
// carry_plan.cpp — 経路の入口と、経路で使う小さな幾何の関数
// ----------------------------------------------------------------------------
// 経路は PC で解いて carry_baked_plan.h に焼き込み、実機はそれを読むだけにする
// （bake_plan.sh がビルドのたびに必要なら作り直す）。実機でソルバを走らせると
// 数秒止まるうえ、走る経路を事前に図で確かめられないため。
// 焼いた経路が無いとき・use_baked_plan=false のときだけ、その場で解く
// （PC のツールとホストのテストが使う）。
// ============================================================================
#include "carry_plan.h"
#if __has_include("carry_baked_plan.h")
#include "carry_baked_plan.h"
#endif
#include <cmath>

namespace {
constexpr double PI = 3.141592653589793;
}

double carry_distance(CarryPoint a,CarryPoint b) { return std::hypot(a.x-b.x,a.y-b.y); }
CarryPoint carry_add(CarryPoint a,CarryPoint b) { return {a.x+b.x,a.y+b.y}; }
CarryPoint carry_scale(CarryPoint a,double s) { return {a.x*s,a.y*s}; }
CarryPoint carry_direction(double h) { return {std::sin(h*PI/180),std::cos(h*PI/180)}; }
double carry_heading(CarryPoint a,CarryPoint b) { return std::atan2(b.x-a.x,b.y-a.y)*180/PI; }
double carry_segment_distance(CarryPoint p,CarryPoint a,CarryPoint b) {
    const double dx=b.x-a.x,dy=b.y-a.y,l=dx*dx+dy*dy;
    double t=l>0 ? ((p.x-a.x)*dx+(p.y-a.y)*dy)/l : 0;
    if (t<0) t=0;
    if (t>1) t=1;
    return carry_distance(p,{a.x+t*dx,a.y+t*dy});
}

// 段の種類の名前。ログと、焼いた経路のコメントに出る。
const char* carry_kind_name(CarryKind k) {
    switch(k) {
    case CarryKind::TRANSIT:return "transit";
    case CarryKind::CONTACT:return "contact";
    case CarryKind::PUSH:return "push";
    case CarryKind::RELEASE:return "release";
    case CarryKind::RELEASE_PIVOT:return "release_pivot";
    case CarryKind::LINE_CROSS_FIX:return "vertical_line_cross_x_fix";
    case CarryKind::LINE_MARK_FIX:return "line_mark_y_fix";
    case CarryKind::CIRCLE_APPROACH:return "circle_tangent_approach";
    case CarryKind::CIRCLE_RUN:return "circle_ccw";
    }
    return "unknown";
}

#ifdef CARRY_BAKED_PLAN_PRESENT
// 焼いた経路をそのまま使う。焼いたときのゲート配置と course_config.h の配置が
// 食い違っていたら失敗にする（古い経路で走らないように）。
bool carry_load_baked_plan(const CarryConfig& c,CarryPlan& p) {
    p.count=0;
    for (int g=0; g<3; g++) {
        if (carry_distance(c.initial[g].a,carry_baked_initial[g].a)>1.0 ||
            carry_distance(c.initial[g].b,carry_baked_initial[g].b)>1.0) {
            p.error="baked plan is for a different gate layout";
            return false;
        }
    }
    if (carry_baked_count<=0 || carry_baked_count>CARRY_MAX_STEPS) {
        p.error="baked plan step count out of range"; return false;
    }
    for (int i=0;i<carry_baked_count;i++) p.steps[i]=carry_baked_steps[i];
    p.count=carry_baked_count;
    for (int g=0; g<3; g++) p.desired[g]=carry_baked_desired[g];
    p.circle_center=carry_baked_circle_center;
    p.circle_entry=carry_baked_circle_entry;
    p.circle_radius_mm=carry_baked_circle_radius_mm;
    p.circle_entry_heading_deg=carry_baked_circle_entry_heading_deg;
    p.circle_increasing=carry_baked_circle_increasing;
    p.error=nullptr;
    return true;
}
#endif

bool carry_build_plan(const CarryConfig& c,CarryPoint at,CarryPlan& p) {
#ifdef CARRY_BAKED_PLAN_PRESENT
    if (c.use_baked_plan) return carry_load_baked_plan(c,p);
#endif
    return carry_build_auto_plan(c,at,p);
}
