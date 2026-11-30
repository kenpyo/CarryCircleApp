SRCLANG := c++
mkfile_path := $(dir $(lastword $(MAKEFILE_LIST)))

# 運搬の経路は PC で解いて carry_baked_plan.h に焼き込み、実機はそれを読むだけにする。
# course_config.h のゲート配置や経路を作るソースが変わったときだけ、ビルドの前に
# bake_plan.sh が自動で作り直す（強制するときは ./bake_plan.sh -f）。
BAKE_LOG := $(shell $(mkfile_path)bake_plan.sh 2>&1; echo "rc=$$?")
$(if $(findstring rc=0,$(BAKE_LOG)),,$(error 経路の焼き込みに失敗しました: $(BAKE_LOG)))
$(if $(filter-out rc=0,$(BAKE_LOG)),$(info $(BAKE_LOG)))

APPL_CXXOBJS += robot_context.o et_drive.o \
lt1_linetrace3.o route_plan.o lt_simple.o carry_front.o \
carry_plan.o carry_layout.o layout_auto_plan.o carry_pinwheel.o \
carry_run.o carry_turn.o carry_load.o carry_arm.o circle_run.o
APPL_DIRS += $(mkfile_path)lt1_front
APPL_LIBS += -lm
