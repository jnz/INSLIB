# Makefile for INSLIB
#
# Builds/runs the sanity + integration tests of the library in src/.
#
# Cross-platform: detects Windows vs. POSIX (Linux/macOS) and picks the
# right executable suffix, run prefix and clean command automatically.
#
# Usage:
#   make               build the test binaries
#   make test          build, then run the unit/integration test binaries
#                      plus the replay gates (simulated, crazyflie, datasets)
#   make test-asan     (POSIX) rebuild + run the tests under ASan/UBSan
#                      (turns memory errors/UB into hard failures)
#   make datasets      run the real-world dataset replay tests on their own
#                      (`make test` runs them too)
#   make simulated     gate replay.c + check_simulated.py on the committed
#                      synthetic datasets
#   make reqs          check the requirements database (requirements/)
#   make format        apply clang-format (style: .clang-format) to all
#                      project C sources (src/, tests/, datasets/,
#                      python/csrc/ -- not the generated src/wmm_*.h
#                      tables)
#   make format-check  same file set, but only verify: exits non-zero if
#                      anything is not clang-format clean (CI gate)
#   make cppcheck      static analysis (cppcheck) over the same file set,
#                      not part of `make test`, run on demand or in CI
#   make clang-tidy    static analysis (clang-tidy, config: .clang-tidy)
#                      over the same file set, also not part of `make test`
#   make stack         worst-case stack usage of every public API function,
#                      gated against the budgets in scripts/stack_usage.cfg
#                      (needs gcc >= 10), not part of `make test`
#   make readme-stack  refresh readme.md's stack usage block from the JSON
#                      of `make stack` (release process step 4)
#   make coverage     (Linux only) build with gcov instrumentation, run
#                      every host test binary (incl. the firmware
#                      config/UBX tests, so embedded/stm32f429 shows up in the
#                      report too) and render an lcov HTML report
#   make check-all     (POSIX) run everything above that's a quality gate
#                      (test, reqs, format-check, cppcheck, clang-tidy,
#                      stack, doxygen -- treating any doc warning as failure --
#                      and coverage), prints a pass/fail summary, exits 1
#                      if anything failed. Pre-push / CI use.
#   make clean         remove the built binaries and (on POSIX) the
#                      coverage build/report
#   make coverage-clean  remove only the coverage build/report
#
# All build output (test binaries, replay, insrcv) lands in build/, kept
# out of the source tree; `make clean` removes it wholesale.
#
# Every Python call goes through $(PYTHON), so a specific interpreter can be
# chosen on the command line, e.g. `make pytest PYTHON=.venv/bin/python`.
#
# On Windows use mingw32-make in place of make.

# --- Platform detection -----------------------------------------------------
ifeq ($(OS),Windows_NT)
    EXE := .exe
    SO  := .dll
    # How a recipe invokes a freshly built binary, and which delete command
    # works, both depend on which shell make actually settled on, not just
    # on $(OS): cmd.exe searches "." implicitly and only understands its own
    # builtins (del, with "/" args parsed as switches), while make prefers
    # sh.exe when one is on PATH (Git Bash, MSYS2) -- sh does NOT search ".",
    # so a bare "replay.exe" fails with "command not found" there, and sh
    # cannot CreateProcess "del" at all since it is not a real executable,
    # only a cmd.exe builtin. Detect once and pick both from that.
    ifneq (,$(findstring sh,$(notdir $(SHELL))))
        RUN := ./
        RM  := rm -f
    else
        RUN :=
        RM  := del /q
    endif
    # A Windows venv ships python.exe only, no python3.exe: a bare "python3"
    # resolves to the Microsoft Store stub (a different interpreter without
    # the venv's packages) or to nothing at all.
    PYTHON ?= python
else
    EXE :=
    SO  := .so
    RM  := rm -f
    RUN := ./
    UNAME_S := $(shell uname -s)
    ifeq ($(UNAME_S),Darwin)
        SO := .dylib
    endif
    PYTHON ?= python3
endif

BUILD_DIR := build

CC       := gcc
CFLAGS   := -Wall -Wextra -std=c11 -D_GNU_SOURCE -g \
            -Wshadow -Wfloat-equal -Wconversion -Wsign-conversion \
            -Wdouble-promotion -Wcast-align -Wformat=2 -Wundef \
            -Wmissing-prototypes -Wstrict-prototypes -Wredundant-decls \
            -Wpointer-arith -Wwrite-strings -Wnull-dereference \
            -Wduplicated-cond -Wduplicated-branches -Wlogical-op \
            -Wbad-function-cast -Wswitch-enum

# The Kalman backend dimensions its scratch matrices from these two
# compile-time limits, which default to 32 each (src/kalman_udu.c).
# INSLIB's largest filter is the 18-state INS, whose process noise input
# matrix G has 12 + 18 - 6 = 24 columns (INS_NOISE_COLS_MAX), so the
# defaults leave several kB of stack unused on every predict step. src/ins.c
# static-asserts both values against INS_UNKNOWNS_MAX/INS_NOISE_COLS_MAX: a
# value too small for the filters is a build error, not a silent overflow.
KFCORE_LIMITS := -DKALMAN_MAX_STATE_SIZE=18 -DKALMAN_MAX_NOISE_SIZE=24
CFLAGS   += $(KFCORE_LIMITS)

HARNESS_CFLAGS := $(CFLAGS) -Wno-double-promotion
INCLUDES := -Isrc
LDLIBS   := -lm

NAV_SRC          := src/ins.c src/geodetic_toolbox.c src/magnetic_model.c src/log.c
MATH_SRC         := src/geodetic_toolbox.c src/magnetic_model.c
SUITE_SRC        := src/ins.c src/geodetic_toolbox.c src/magnetic_model.c src/ahrs.c src/baro_alt.c src/nav_suite.c src/log.c
# Numerical backend (matrix helpers, BLAS subset, UDU filter), taken over
# from the KFCore library.
KFCORE_SRC       := src/linalg.c src/kalman_udu.c src/miniblas.c
# Roll/pitch-only attitude filter (ahrs.c built with AHRS_NO_MAG): everything
# it needs, and deliberately no magnetic_model.c.
AHRS_NOMAG_SRC   := src/ahrs.c src/geodetic_toolbox.c
AHRS_NOMAG_FLAGS := -DAHRS_NO_MAG
KFCORE_SRC_MATH  := src/linalg.c src/miniblas.c

# Every binary is built in one compiler invocation from the .c files
# above, so make has no object files from which to notice a changed
# header. Without this, editing a header (a tuning constant in
# sensor_defaults.h, a struct field) leaves a STALE test binary that
# still passes -- silently reporting a green run for code that was never
# compiled. Listed as an order-independent prerequisite on every target.
NAV_HDR          := $(wildcard src/*.h)
# Unit tests of the numerical backend. They exercise it beyond what the
# filters need (15 states with 27 noise columns), so they are built
# against the backend's own default scratch sizes: the -U drops
# $(KFCORE_LIMITS) again and wins because it comes later on the command line.
LINALG_TEST_SRC  := $(KFCORE_SRC) tests/test_linalg.c
LINALG_TEST_FLAGS := -UKALMAN_MAX_STATE_SIZE -UKALMAN_MAX_NOISE_SIZE

# Firmware configuration store, sensor calibration and config protocol
# (embedded/stm32f429). Everything platform specific in them sits behind
# cfg_port.h, so they build and run on the host against the RAM backed
# flash in tests/test_cfg.c. Without that, the slot rotation and the
# torn-write recovery would only ever be exercised on the target, where
# a power cut in the middle of a save is not something one can arrange
# on demand.
FW_DIR      := embedded/stm32f429/Core
FW_CFG_SRC  := $(FW_DIR)/Src/inslib_sensor/cfg.c \
               $(FW_DIR)/Src/inslib_sensor/cal.c \
               $(FW_DIR)/Src/inslib_sensor/cfg_ubx.c \
               $(FW_DIR)/Src/inslib_sensor/ubx.c \
               $(FW_DIR)/Src/inslib_sensor/imu_saturation.c
FW_INCLUDES := -I$(FW_DIR)/Inc
FW_HDR      := $(wildcard $(FW_DIR)/Inc/inslib/*.h)

# Rover side radio ranging (air protocol, session state machine, burst
# processing), tested on the host against a simulated radio. The test
# lives under embedded/ itself: it is private firmware, not part of the
# public export.
FW_RNG_SRC  := $(FW_DIR)/Src/inslib_sensor/lora_proto.c                $(FW_DIR)/Src/inslib_sensor/ranging.c
FW_RNG_TEST := embedded/tests/test_ranging.c
# Rover against real anchors over a simulated air interface. The second
# anchor is anchor.c compiled once more under other names.
FW_RNG_E2E_SRC := $(FW_RNG_SRC) $(FW_DIR)/Src/inslib_sensor/anchor.c                   embedded/tests/anchor_second_instance.c
FW_RNG_E2E  := embedded/tests/test_ranging_e2e.c
# Camera trigger and exposure timestamps, plus their UBX frame.
FW_CAM_SRC  := $(FW_DIR)/Src/inslib_sensor/camsync.c \
               $(FW_DIR)/Src/inslib_sensor/ubx.c \
               $(FW_DIR)/Src/inslib_sensor/imu_saturation.c
FW_CAM_TEST := embedded/tests/test_camsync.c

TEST_CORE := $(BUILD_DIR)/test_core$(EXE)
TEST_MATH := $(BUILD_DIR)/test_math$(EXE)
TEST_LINALG := $(BUILD_DIR)/test_linalg$(EXE)
TEST_AHRS := $(BUILD_DIR)/test_ahrs$(EXE)
TEST_AHRS_NOMAG := $(BUILD_DIR)/test_ahrs_nomag$(EXE)
TEST_BARO := $(BUILD_DIR)/test_baro$(EXE)
TEST_LOG  := $(BUILD_DIR)/test_log$(EXE)
TEST_YAML := $(BUILD_DIR)/test_yaml$(EXE)
TEST_CFG  := $(BUILD_DIR)/test_cfg$(EXE)
TEST_RNG  := $(BUILD_DIR)/test_ranging$(EXE)
TEST_RNG_E2E := $(BUILD_DIR)/test_ranging_e2e$(EXE)
TEST_CAM  := $(BUILD_DIR)/test_camsync$(EXE)
REPLAY    := $(BUILD_DIR)/replay$(EXE)
INSRCV    := $(BUILD_DIR)/insrcv$(EXE)

# embedded/ only exists in the source (internal) repo - the public repo and
# its CI build without it. test_cfg needs it directly (it exercises the
# firmware's config store on the host, see the comment above), so it is
# built/run only when embedded/ is actually present, rather than failing
# the whole build for everyone else.
HAVE_EMBEDDED := $(wildcard $(FW_DIR)/Src/inslib_sensor/cfg.c)
ifneq ($(HAVE_EMBEDDED),)
# The reference board's host tools (embedded/tools) are tested next to the
# public ones by `make pytest`.
PYTEST_DIRS := python/tests embedded/tests
ALL_TEST_CFG := $(TEST_CFG) $(TEST_RNG) $(TEST_RNG_E2E) $(TEST_CAM)
RUN_TEST_CFG := $(RUN)$(TEST_CFG)
RUN_TEST_RNG := $(RUN)$(TEST_RNG)
RUN_TEST_RNG_E2E := $(RUN)$(TEST_RNG_E2E)
RUN_TEST_CAM := $(RUN)$(TEST_CAM)
else
PYTEST_DIRS := python/tests
ALL_TEST_CFG :=
# No leading @: Make's @-silencing is resolved on the literal recipe text
# before variable expansion, so an @ hidden inside this variable would
# reach the shell literally instead of silencing the line.
RUN_TEST_CFG := echo "test_cfg: skipped, embedded/ not present (public repo)"
RUN_TEST_RNG := echo "test_ranging: skipped, embedded/ not present (public repo)"
RUN_TEST_RNG_E2E := echo "test_ranging_e2e: skipped, embedded/ not present (public repo)"
RUN_TEST_CAM := echo "test_camsync: skipped, embedded/ not present (public repo)"
endif

# --- Toolchain check (Windows) ----------------------------------------------
# Without this, a missing compiler shows up as a bare "gcc: command not
# found" from inside a recipe, halfway down a wall of build output. Catch it
# before anything runs and say what to do about it. Deliberately no search
# of "likely" install directories: those guesses are wrong on most machines,
# and the fix is the same wherever the toolchain lives.
ifeq ($(OS),Windows_NT)

# "gcc -dumpmachine" prints ONE token (x86_64-w64-mingw32) when it works,
# while every shell's "not found" message is several words. Comparing the
# word count keeps the probe independent of which shell make picked (sh or
# cmd) and of its language -- a German cmd says "nicht gefunden", so
# searching for "not" would not do.
ifneq (1,$(words $(shell gcc -dumpmachine 2>&1)))

# Goals that actually compile. clean/reqs/format/doc must keep working
# without a compiler, so only abort for these (no goal at all means the
# default target, which builds).
CC_GOALS := all test test-asan check-all coverage readme-coverage \
            $(TEST_CORE) $(TEST_MATH) $(TEST_LINALG) $(TEST_AHRS) $(TEST_AHRS_NOMAG) $(TEST_BARO) \
            $(TEST_LOG) test_core test_math test_linalg test_ahrs test_ahrs_nomag test_baro test_log \
            $(REPLAY) replay $(INSRCV) insrcv \
            pylib pytest datasets datasets-fog datasets-kfgins datasets-kfgins-faults \
            datasets-tunnel datasets-tunnel-nhc datasets-tunnel-odometry \
            datasets-pedestrian datasets-inertial-roundtrip simulated crazyflie

define CC_MISSING_MSG

  gcc was not found on PATH.

  Windows has no compiler on PATH by default, and MinGW-w64 / MSYS2
  installers usually do not add one either. Put your toolchain's bin
  directory on PATH for this shell and re-run make:

      cmd:       set "PATH=<toolchain>\bin;%PATH%"
      Git Bash:  export PATH="/c/<toolchain>/bin:$$PATH"

  Some MinGW-w64 distributions ship a mingwvars.bat / mingwvars.sh in the
  install root that does exactly this -- run (or source) it instead. MSYS2
  users can start its "MSYS2 MinGW 64-bit" shell, which comes preset.

  For VS Code's build tasks and the debugger, add that bin directory to
  your user PATH permanently (Windows Settings > "Edit environment
  variables for your account") and restart VS Code -- they inherit PATH at
  startup, so a per-shell setup does not reach them.

  No toolchain installed yet? Get MinGW-w64 or MSYS2. To build just the
  Python binding without gcc, use build_pylib_msvc.bat (MSVC).

endef

ifneq (,$(filter $(CC_GOALS),$(or $(MAKECMDGOALS),all)))
$(error $(CC_MISSING_MSG))
endif

endif
endif

.PHONY: all test clean coverage coverage-clean readme-coverage datasets datasets-kfgins \
        datasets-kfgins-faults \
        datasets-fog datasets-tunnel datasets-tunnel-nhc datasets-tunnel-odometry \
        datasets-pedestrian datasets-inertial-roundtrip \
        simulated crazyflie tutorials reqs pylib pytest wmm udu-vectors doc doxygen test-asan \
        format format-check cppcheck clang-tidy stack readme-stack check-all insrcv \
        test_core test_math test_ahrs test_ahrs_nomag test_baro test_log test_cfg test_yaml \
        replay inspostgui-exe

# --- Build output directory --------------------------------------------------
# Order-only prerequisite (the "|" below) on every binary rule: it only
# needs to exist before linking, its own timestamp must never force a
# relink of an otherwise up-to-date binary.
$(BUILD_DIR):
ifneq (,$(findstring del,$(RM)))
	@if not exist $(BUILD_DIR) mkdir $(BUILD_DIR)
else
	@mkdir -p $(BUILD_DIR)
endif

# Bare-name convenience aliases (e.g. `make test_core`, matching the
# .vscode/tasks.json labels) for the $(EXE)-suffixed real targets above.
test_core: $(TEST_CORE)
test_math: $(TEST_MATH)
test_linalg: $(TEST_LINALG)
test_ahrs: $(TEST_AHRS)
test_ahrs_nomag: $(TEST_AHRS_NOMAG)
test_baro: $(TEST_BARO)
test_log:  $(TEST_LOG)
test_yaml: $(TEST_YAML)
ifneq ($(HAVE_EMBEDDED),)
test_cfg:  $(TEST_CFG)
else
test_cfg:
	@echo "test_cfg: skipped, embedded/ not present (public repo)"
endif
replay:    $(REPLAY)

# Suppress the optional debug-log facility (src/log.h) in the filter
# unit/integration tests: they deliberately drive the filters through
# thousands of injected faults/outliers, and every LOG_WARN would
# otherwise drown the terse ok/FAIL output in noise (verified: over
# 2000 chi2-downweight lines in one run without this). test_log itself
# is excluded - it specifically exercises level filtering across the
# full range and so pins the INFO ceiling explicitly, since log.h's
# default is lower.
# Not applied to $(CFLAGS)/pylib/replay/insrcv: consumers of the
# library get log.h's default ceiling - only this repo's own noisy
# fault-injection tests opt out.
TEST_LOG_LEVEL_CFLAGS := -DLOG_LEVEL=LOG_LEVEL_NONE
TEST_LOG_INFO_CFLAGS  := -DLOG_LEVEL=LOG_LEVEL_INFO

all: $(TEST_CORE) $(TEST_MATH) $(TEST_LINALG) $(TEST_AHRS) $(TEST_AHRS_NOMAG) $(TEST_BARO) $(TEST_LOG) \
     $(TEST_YAML) $(ALL_TEST_CFG)

$(TEST_CORE): $(NAV_SRC) $(KFCORE_SRC) tests/test_ins_core.c $(NAV_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(TEST_LOG_LEVEL_CFLAGS) $(INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

$(TEST_MATH): $(MATH_SRC) $(KFCORE_SRC_MATH) tests/test_ins_math.c $(NAV_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

$(TEST_LINALG): $(LINALG_TEST_SRC) $(NAV_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(LINALG_TEST_FLAGS) $(INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

$(TEST_AHRS): $(SUITE_SRC) $(KFCORE_SRC) tests/test_ahrs.c tests/test_imu_dither.h $(NAV_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(TEST_LOG_LEVEL_CFLAGS) $(INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

# Neither magnetic_model.c nor log.c is linked (logging is compiled out), so
# the build itself proves the magnetometer-free ahrs.c is self-contained.
$(TEST_AHRS_NOMAG): $(AHRS_NOMAG_SRC) $(KFCORE_SRC) tests/test_ahrs_nomag.c $(NAV_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(TEST_LOG_LEVEL_CFLAGS) $(AHRS_NOMAG_FLAGS) $(INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

$(TEST_BARO): $(SUITE_SRC) $(KFCORE_SRC) tests/test_baro.c tests/test_imu_dither.h $(NAV_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(TEST_LOG_LEVEL_CFLAGS) $(INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

$(TEST_LOG): src/log.c tests/test_log.c $(NAV_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(TEST_LOG_INFO_CFLAGS) $(INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

# The config.yaml helpers the two harnesses share (YAML subset reader, IMU
# mounting). Header only, so this needs nothing but -Itools and the test
# file itself.
$(TEST_YAML): tests/test_yaml.c tools/mini_yaml.h tools/imu_mount.h | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) -Itools $(filter %.c,$^) $(LDLIBS) -o $@

$(TEST_CFG): $(FW_CFG_SRC) tests/test_cfg.c $(FW_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(FW_INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

$(TEST_RNG): $(FW_RNG_SRC) $(FW_RNG_TEST) $(FW_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(FW_INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

$(TEST_RNG_E2E): $(FW_RNG_E2E_SRC) $(FW_RNG_E2E) $(FW_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(FW_INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

$(TEST_CAM): $(FW_CAM_SRC) $(FW_CAM_TEST) $(FW_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(FW_INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

test: all
	$(RUN)$(TEST_CORE)
	$(RUN)$(TEST_MATH)
	$(RUN)$(TEST_LINALG)
	$(RUN)$(TEST_AHRS)
	$(RUN)$(TEST_AHRS_NOMAG)
	$(RUN)$(TEST_BARO)
	$(RUN)$(TEST_LOG)
	$(RUN)$(TEST_YAML)
	$(RUN_TEST_CFG)
	$(RUN_TEST_RNG)
	$(RUN_TEST_RNG_E2E)
	$(RUN_TEST_CAM)
	@$(MAKE) --no-print-directory simulated
	@$(MAKE) --no-print-directory crazyflie
	@$(MAKE) --no-print-directory tutorials
	@$(MAKE) --no-print-directory datasets

tests: test

# --- Sanitizer test run (ASan + UBSan, POSIX/gcc only) ------------------------
# Separate binaries so the normal build stays uninstrumented. Findings are
# non-recoverable: any memory error or UB aborts the run -> non-zero exit.
# Rationale: the corrupted-covariance fail-safe tests (REQ-SYS-005) run the
# filter math on broken UDU factors; "does not crash" is only meaningful if
# out-of-bounds accesses and UB are detected (REQ-VER-007).
SAN_FLAGS := -fsanitize=address,undefined -fno-sanitize-recover=all -O1

ifeq ($(OS),Windows_NT)
test-asan:
	@echo "make test-asan is POSIX-only (needs gcc ASan/UBSan)." && exit 1
else
test-asan: | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(TEST_LOG_LEVEL_CFLAGS) $(SAN_FLAGS) $(INCLUDES) $(NAV_SRC) $(KFCORE_SRC) tests/test_ins_core.c $(LDLIBS) -o $(BUILD_DIR)/test_core_asan
	$(CC) $(HARNESS_CFLAGS) $(SAN_FLAGS) $(INCLUDES) $(MATH_SRC) $(KFCORE_SRC_MATH) tests/test_ins_math.c $(LDLIBS) -o $(BUILD_DIR)/test_math_asan
	$(CC) $(HARNESS_CFLAGS) $(LINALG_TEST_FLAGS) $(SAN_FLAGS) $(INCLUDES) $(LINALG_TEST_SRC) $(LDLIBS) -o $(BUILD_DIR)/test_linalg_asan
	$(CC) $(HARNESS_CFLAGS) $(TEST_LOG_LEVEL_CFLAGS) $(SAN_FLAGS) $(INCLUDES) $(SUITE_SRC) $(KFCORE_SRC) tests/test_ahrs.c $(LDLIBS) -o $(BUILD_DIR)/test_ahrs_asan
	$(CC) $(HARNESS_CFLAGS) $(TEST_LOG_LEVEL_CFLAGS) $(AHRS_NOMAG_FLAGS) $(SAN_FLAGS) $(INCLUDES) $(AHRS_NOMAG_SRC) $(KFCORE_SRC) tests/test_ahrs_nomag.c $(LDLIBS) -o $(BUILD_DIR)/test_ahrs_nomag_asan
	$(CC) $(HARNESS_CFLAGS) $(TEST_LOG_LEVEL_CFLAGS) $(SAN_FLAGS) $(INCLUDES) $(SUITE_SRC) $(KFCORE_SRC) tests/test_baro.c $(LDLIBS) -o $(BUILD_DIR)/test_baro_asan
	$(CC) $(HARNESS_CFLAGS) $(TEST_LOG_INFO_CFLAGS) $(SAN_FLAGS) $(INCLUDES) src/log.c tests/test_log.c $(LDLIBS) -o $(BUILD_DIR)/test_log_asan
ifneq ($(HAVE_EMBEDDED),)
	$(CC) $(HARNESS_CFLAGS) $(SAN_FLAGS) $(FW_INCLUDES) $(FW_CFG_SRC) tests/test_cfg.c $(LDLIBS) -o $(BUILD_DIR)/test_cfg_asan
	$(CC) $(HARNESS_CFLAGS) $(SAN_FLAGS) $(FW_INCLUDES) $(FW_RNG_SRC) $(FW_RNG_TEST) $(LDLIBS) -o $(BUILD_DIR)/test_ranging_asan
	$(CC) $(HARNESS_CFLAGS) $(SAN_FLAGS) $(FW_INCLUDES) $(FW_RNG_E2E_SRC) $(FW_RNG_E2E) $(LDLIBS) -o $(BUILD_DIR)/test_ranging_e2e_asan
	$(CC) $(HARNESS_CFLAGS) $(SAN_FLAGS) $(FW_INCLUDES) $(FW_CAM_SRC) $(FW_CAM_TEST) $(LDLIBS) -o $(BUILD_DIR)/test_camsync_asan
endif
	./$(BUILD_DIR)/test_core_asan
	./$(BUILD_DIR)/test_math_asan
	./$(BUILD_DIR)/test_linalg_asan
	./$(BUILD_DIR)/test_ahrs_asan
	./$(BUILD_DIR)/test_ahrs_nomag_asan
	./$(BUILD_DIR)/test_baro_asan
	./$(BUILD_DIR)/test_log_asan
ifneq ($(HAVE_EMBEDDED),)
	./$(BUILD_DIR)/test_cfg_asan
	./$(BUILD_DIR)/test_ranging_asan
	./$(BUILD_DIR)/test_ranging_e2e_asan
	./$(BUILD_DIR)/test_camsync_asan
else
	@echo "test_cfg_asan: skipped, embedded/ not present (public repo)"
endif
endif

# --- Worst-case stack usage (scripts/stack_usage.py) --------------------------
# Compiles the library with the compiler at hand and takes GCC's
# -fcallgraph-info=su output (frame size of every function plus the call
# graph, after inlining) to compute the deepest call chain of every public
# API function. Fails on recursion, VLA/alloca, a call through a function
# pointer or into a library function without a stack figure, and on a
# budget overrun. Figures for library functions, function pointer targets
# and the budgets live in scripts/stack_usage.cfg, the budgets there are for
# x86_64. Needs GCC >= 10.
# Fortify-source and stack-protector are distro-injected hardening a
# from-source embedded build does not carry, they add calls to libc
# helpers (__memcpy_chk, __stack_chk_fail, ...) under names the cfg does
# not track, so both are turned off to measure the library's own frames.
STACK_CC     ?= $(CC)
STACK_CFLAGS := -std=c11 -O2 -D_GNU_SOURCE -U_FORTIFY_SOURCE -fno-stack-protector \
                $(KFCORE_LIMITS) $(INCLUDES)

stack: $(SUITE_SRC) $(KFCORE_SRC) $(NAV_HDR) scripts/stack_usage.cfg scripts/stack_usage.py | $(BUILD_DIR)
	$(PYTHON) scripts/stack_usage.py --config scripts/stack_usage.cfg --cc $(STACK_CC) \
	    --cflags="$(STACK_CFLAGS)" --build-dir $(BUILD_DIR)/stack \
	    --json $(BUILD_DIR)/stack/stack_usage.json $(SUITE_SRC) $(KFCORE_SRC)

# Refresh the "Worst-case stack usage" block in readme.md from the JSON of
# `make stack` (scripts/update_readme_stack.py). Host (x86_64) figures only,
# on purpose - the readme is public and only needs to show stack usage is
# under control; embedded/stm32f429's own cross-compiled numbers from its
# `make stack` stay an embedded/ concern. Release process step 4 in
# CLAUDE.md.
readme-stack: stack
	$(PYTHON) scripts/update_readme_stack.py

# --- Requirements database (see requirements/README.md) ----------------------
# requirements/ is internal-only (see scripts/public_export.exclude in the
# source repo) - the public repo and its CI build without it, so this gate
# is skipped there rather than failed.
reqs:
ifeq ($(wildcard requirements/check_reqs.py),)
	@echo "reqs: skipped, requirements/ not present (public repo)"
else
	$(PYTHON) requirements/check_reqs.py
endif

# --- Code formatting (clang-format, style rules in .clang-format) ------------
# Covers all C sources we own; excludes the generated WMM lookup tables (make wmm
# rewrites them, so formatting would just churn).
#
# clang-format's verdict depends on its exact version, which
# scripts/fetch_ci_clang_format.sh pins (ci.yml runs it too). If it has
# vendored that copy, use it instead of whatever is on PATH, so `make
# format`/`format-check` agree with CI on any machine.
CLANG_FORMAT_VENDORED := .tools/clang-format/clang_format/data/bin/clang-format
CLANG_FORMAT := $(if $(wildcard $(CLANG_FORMAT_VENDORED)),$(CLANG_FORMAT_VENDORED),clang-format)
FORMAT_SRC   := $(filter-out src/wmm_lut.h src/wmm_test_vectors.h \
                             tests/udu_takasu_vectors.h, \
                $(wildcard src/*.c src/*.h tests/*.c tests/*.h \
                           datasets/*.c datasets/*.h \
                           python/csrc/*.c python/csrc/*.h))

format:
	@echo "using $$($(CLANG_FORMAT) --version)"
	$(CLANG_FORMAT) -i $(FORMAT_SRC)

format-check:
	@echo "using $$($(CLANG_FORMAT) --version)"
	$(CLANG_FORMAT) --dry-run -Werror $(FORMAT_SRC)

# --- Static analysis (cppcheck) -----------------------------------------------
# Production code only (src/, datasets/, python/csrc/ - not tests/, not
# the generated WMM tables, narrower
# than `format`'s file set, which does cover tests/). Catches bug classes
# -Wall -Wextra don't (NULL derefs, dead stores, suspicious patterns) -
# complements, doesn't replace, the compiler warnings.
# Not part of `make test` (like test-asan): run on demand or in CI.
# False positives get an inline `// cppcheck-suppress <id>` right above
# the flagged line (see src/ahrs.c) rather than a blanket --suppress.
#
# Like clang-format, the verdict depends on the exact version. CI uses
# ubuntu-22.04's cppcheck 2.7, scripts/fetch_ci_static_analysis.sh vendors
# that same version into .tools/, and if it is there it wins over the one
# on PATH, so `make cppcheck` agrees with CI on a newer distribution too.
CPPCHECK_VENDORED := .tools/cppcheck/cppcheck
CPPCHECK     := $(if $(wildcard $(CPPCHECK_VENDORED)),$(CPPCHECK_VENDORED),cppcheck)
CPPCHECK_SRC := $(filter-out tests/%, $(filter %.c, $(FORMAT_SRC)))

cppcheck:
	@echo "using $$($(CPPCHECK) --version)"
	$(CPPCHECK) --enable=warning,style,performance,portability \
	            --std=c11 --language=c --inline-suppr --error-exitcode=1 \
	            --suppress=missingIncludeSystem \
	            --suppress=normalCheckLevelMaxBranches \
	            $(INCLUDES) $(CPPCHECK_SRC)

# --- Static analysis (clang-tidy) ----------------------------------------------
# Same (production-only) file set as cppcheck, checks/exclusions/
# header-filter live in .clang-tidy (auto-discovered) rather than on the
# command line. Different bug classes than cppcheck (deeper dataflow via
# clang's static analyzer), not part of `make test`, run on demand or in CI.
#
# Version pinning as for cppcheck above: ubuntu-22.04's clang-tidy 14 in
# CI, the same major release from scripts/fetch_ci_static_analysis.sh in
# .tools/ when present. That copy ships without the compiler builtin
# headers (stddef.h, stdbool.h), so it gets the host compiler's.
CLANG_TIDY_VENDORED := .tools/clang-tidy/clang_tidy/data/bin/clang-tidy
ifneq ($(wildcard $(CLANG_TIDY_VENDORED)),)
CLANG_TIDY := $(CLANG_TIDY_VENDORED) \
              --extra-arg=-isystem$(shell $(CC) -print-file-name=include)
else
CLANG_TIDY := clang-tidy
endif

clang-tidy:
	@echo "using clang-tidy $$($(firstword $(CLANG_TIDY)) --version | sed -n 's/.*version //p')"
	$(CLANG_TIDY) $(CPPCHECK_SRC) -- -std=c11 -D_GNU_SOURCE $(INCLUDES)

# --- Documentation (see doc/) -------------------------------------------------
# `make doc` builds two independent artifacts: doc/INSLIB_manual.pdf
# (architecture, design decisions, math models, needs latexmk or pdflatex)
# and the Doxygen API reference under doc/doxygen/ (needs doxygen, see
# doc/Doxyfile). Neither is part of `make test`. `make doxygen` builds
# only the latter.
doc:
	$(MAKE) -C doc

doxygen:
	$(MAKE) -C doc doxygen

# --- World Magnetic Model lookup tables --------------------------------------
# Regenerates the committed src/wmm_lut.h and src/wmm_test_vectors.h from
# the WMM coefficients. Run only when the WMM epoch changes (e.g. 2030) or
# the model is updated - the generated headers are committed, so this is
# deliberately NOT part of the normal build/test path. Needs pygeomag:
#   pip install -r magneticmodel/requirements.txt
#
# After regenerating, run the error analysis and read its numbers before
# committing the new tables:
#   python3 magneticmodel/wmm_error_analysis.py --step 1 --years 5
# It re-measures the interpolated table against the exact spherical-harmonics
# model and reports the residual error outside the dip pole exclusion zone,
# which is what REQ-SYS-018 and MAGNETIC_DIP_POLE_EXCLUSION_DEG rest on. The
# dip poles drift (the northern one by ~33 km per year), so the radius wants a
# fresh look at every epoch. It reports rather than passes or fails, hence a
# separate manual step and not a recipe line here.
wmm:
	$(PYTHON) magneticmodel/generate_wmm_grid.py
	$(PYTHON) magneticmodel/generate_test_vectors.py

# Regenerates the committed tests/udu_takasu_vectors.h (double precision
# Takasu reference for scenario_udu_vs_takasu, REQ-NAV-002). Needs numpy only
# and is only necessary when the cases in the generator change.
udu-vectors:
	$(PYTHON) scripts/generate_udu_takasu_vectors.py

# --- Real-world replay tests -------------------------------------------------
# Dataset bundle contract: doc/INSLIB_manual.tex, section "config.yaml"
# (schema) and datasets/replay_format.py (CSV column contract).
# `make datasets` runs one sub-target per dataset, add new datasets to
# the list below. Every dataset here is committed and deterministic, so
# `make test` runs the whole list as a regression gate -- a new entry
# below is picked up by `make test` without a second edit.
datasets: datasets-fog datasets-kfgins datasets-kfgins-faults datasets-tunnel \
          datasets-tunnel-nhc datasets-tunnel-odometry datasets-pedestrian \
          datasets-inertial-roundtrip

$(REPLAY): $(SUITE_SRC) $(KFCORE_SRC) tools/replay.c tools/imu_mount.h $(NAV_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

# --- Live UBX receiver (UDP in, nav_suite, PlotJuggler out) -----------------
# Reads the sensor board's UBX stream off a serial port, drives nav_suite
# and publishes to PlotJuggler over UDP/JSON. Needs the socket library on
# Windows (ws2_32); POSIX has sockets and termios in libc.
ifeq ($(OS),Windows_NT)
INSRCV_LDLIBS := $(LDLIBS) -lws2_32
else
INSRCV_LDLIBS := $(LDLIBS)
endif

insrcv: $(INSRCV)

$(INSRCV): $(SUITE_SRC) $(KFCORE_SRC) tools/insrcv.c tools/mini_yaml.h tools/imu_mount.h tools/mini_mavlink.h \
           $(NAV_HDR) | $(BUILD_DIR)
	$(CC) $(HARNESS_CFLAGS) $(INCLUDES) $(filter %.c,$^) $(INSRCV_LDLIBS) -o $@

# --- Python binding: shared library loaded by the INSLIB package (ctypes) ----
PYLIB     := python/INSLIB/libINSLIB$(SO)
PYLIB_SRC := $(SUITE_SRC) $(KFCORE_SRC) python/csrc/ins_capi.c

pylib: $(PYLIB)

# Windows folder with tools/inspostgui.py and everything it needs, no Python
# installation required: build/dist/inspostgui/inspostgui.exe. Needs
# `pip install -r scripts/requirements-exe.txt`, see
# scripts/inspostgui.spec. Not part of `make test`.
inspostgui-exe: $(PYLIB)
	@$(PYTHON) -c "import PyInstaller" 2>/dev/null || { \
	    echo "PyInstaller is missing in: $$($(PYTHON) -c 'import sys; print(sys.executable)')"; \
	    echo "Install it with: $(PYTHON) -m pip install -r scripts/requirements-exe.txt"; \
	    echo "(or pick another interpreter: make inspostgui-exe PYTHON=<path>)"; \
	    exit 1; }
	$(PYTHON) -m PyInstaller --noconfirm --distpath $(BUILD_DIR)/dist --workpath $(BUILD_DIR)/pyinstaller scripts/inspostgui.spec

# $(NAV_HDR) and the capi header are prerequisites like everywhere else:
# without them a header-only change (a tuning constant in sensor_defaults.h,
# say) leaves a stale .dll behind, and every Python consumer -
# replay.py, check_simulated.py, the pytest suite - silently keeps
# reporting the OLD behaviour while the C harness reports the new one.
$(PYLIB): $(PYLIB_SRC) $(NAV_HDR) python/csrc/ins_capi.h
	$(CC) $(CFLAGS) -fPIC -shared -Ipython/csrc $(INCLUDES) $(filter %.c,$^) $(LDLIBS) -o $@

# Smoke-test the Python binding (uses pytest if present, else standalone).
# Not part of `make test`: the Python side is outside the C test gate.
# The fallback globs the same test_*.py set pytest would collect (each file
# has a __main__ runner exiting non-zero on failure), so a new test file
# cannot silently go unrun on a machine without pytest. It keeps going after
# a failure and reports every failing file, then exits non-zero.
pytest: $(PYLIB)
	@if $(PYTHON) -c "import pytest" 2>/dev/null; then \
	    $(PYTHON) -m pytest $(PYTEST_DIRS) -q; \
	else \
	    echo "(pytest not installed - running standalone runner)"; \
	    failed=""; \
	    for t in $(foreach d,$(PYTEST_DIRS),$(wildcard $(d)/test_*.py)); do \
	        echo "--> $$t"; \
	        $(PYTHON) "$$t" || failed="$$failed $$t"; \
	    done; \
	    if [ -n "$$failed" ]; then \
	        echo "standalone runner failures:$$failed"; \
	        exit 1; \
	    fi; \
	    echo "standalone runner: all test files passed"; \
	fi

# The code in tutorial/*.md, built and run as the text says and compared with
# the printed expected output (REQ-VER-042). The C programs need only the
# compiler, the Python scripts the binding, so the library is built first.
tutorials: $(PYLIB)
	CC="$(CC)" $(PYTHON) python/tests/test_tutorials.py

# Real MEMS ADAHRS vs. an independent FOG strapdown attitude reference, real
# GNSS position/velocity aiding (see datasets/fog/config.yaml).
datasets-fog: $(REPLAY)
	$(RUN)$(REPLAY) datasets/fog

# KF-GINS Dataset: Leador-A15 FOG + RTK-GNSS (https://github.com/i2Nav-WHU/KF-GINS/dataset).
datasets-kfgins: $(REPLAY)
	$(RUN)$(REPLAY) datasets/kfgins/config.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_vel.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_vel_outage.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_vel_outage_nhc.yaml

# The same trial with synthetic GNSS faults and L1 single point fixes
# (REQ-VER-050): spikes, a wrong RTK fix, multipath, honest degradation,
# velocity spikes, lasting steps and 500 m blunders, written by
# tools/gnss_faults.py with fixed seeds (python/tests/test_gnss_faults.py
# checks that the committed files are what it writes). INSLIB runs with its
# chi2 gate on, so these gate the outlier handling.
datasets-kfgins-faults: $(REPLAY)
	$(RUN)$(REPLAY) datasets/kfgins/config_fault_spike.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_fault_wrong_fix.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_fault_multipath.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_fault_degraded.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_fault_vel_spike.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_fault_step.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_fault_big_step.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_fault_gross.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_spp.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_spp_spike.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_spp_multipath.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_spp_vel_spike.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_spp_step.yaml
	$(RUN)$(REPLAY) datasets/kfgins/config_spp_gross.yaml

# Car through a road tunnel: real u-blox fixes across a 94 s total GNSS
# blackout, the only recording here that drives the coasting expiry, the
# quality-loss re-arm and the origin carry on real receiver behaviour.
# Attitude is not scored (no attitude reference), see the header of
# datasets/tunnel/config.yaml for what the numbers do and do not mean.
datasets-tunnel: $(REPLAY)
	$(RUN)$(REPLAY) datasets/tunnel

# The same tunnel again, but the branch where the filter keeps its 3D
# solution for the whole outage instead of giving it up: gated on the
# coasting re-acquisition error (REQ-VER-029, REQ-VER-031), not on the
# whole-run RMS, which on such a dataset rewards abandoning the coast. Also
# the only committed dataset running the non-holonomic lateral constraint
# (REQ-NAV-077). Same tunnel as datasets/tunnel, driven the other way, and
# therefore not independent evidence about tunnels, see REQ-VER-031.
datasets-tunnel-nhc: $(REPLAY)
	$(RUN)$(REPLAY) datasets/tunnel_nhc

# The same Wattkopf tunnel once more, in the direction of datasets/tunnel, but
# with OBD2 wheel speed: the only real-data check of the absolute speed aiding
# (REQ-NAV-068). Gated tight enough that the exit error fails when the
# odometry stops helping, see REQ-VER-032.
datasets-tunnel-odometry: $(REPLAY)
	$(RUN)$(REPLAY) datasets/tunnel_odometry

# Hand-carried pedestrian, three recordings on one route: with corrections,
# without corrections, and outdoors only. The reference is a second estimator
# fed the same measurements, so the scored numbers are the difference between
# two filters, not an accuracy. See each info_*.txt.
PEDESTRIAN_DATASETS := datasets/pedestrian/05_outdoor_to_indoor_no_spartn \
                       datasets/pedestrian/06_outdoor_to_indoor \
                       datasets/pedestrian/07_outdoor_only

datasets-pedestrian: $(REPLAY)
	@for d in $(PEDESTRIAN_DATASETS); do \
	    echo "== $$d"; $(RUN)$(REPLAY) $$d || exit 1; \
	done

# Hand-carried, pure-inertial round trip back to the same physical mark: the
# only committed dataset where the truth is "start == end" rather than a
# continuous track, turning the free-inertial position AND yaw drift over a
# full run into a direct, tightly gated regression number (REQ-VER-034).
datasets-inertial-roundtrip: $(REPLAY)
	$(RUN)$(REPLAY) datasets/inertial_roundtrip

# --- Simulated regression datasets --------
# `make simulated` gates BOTH harnesses on the committed synthetic datasets
# (REQ-VER-016): the C harness (replay.c) scores ins + the ARS/AHRS
# sub-filters vs the true reference. The Python harness
# (datasets/check_simulated.py) re-scores ins through the ctypes binding
# AND checks it stays within a factor of the Groves textbook LC filter's own
# accuracy. That harness drives tools/replay.py and owns the pass/fail gates itself.
# Deterministic synthetic data.
SIMULATED_DATASETS := datasets/simulated/profile_1_car \
                      datasets/simulated/profile_3_aircraft

# Scored by the C harness only. check_simulated.py benchmarks against the
# Groves textbook LC filter, which the profiles above are built for and
# these are not.
#
# A_ideal is a noise-free flight (IMU, no sensor noise): the filter error has
# to stay near zero, so any false stillness trigger or modelling fault shows
# up directly in its tight limits.
#
# B_drone is gated twice. Its config.yaml keeps the whole 62-72 s GNSS outage
# inside the coasting window, starts from the reference and scores the
# ARS/AHRS sub-filters. B_drone/config_coasting.yaml replays the same flight
# with a coasting window (4 s) SHORTER than the outage, so the filter goes
# inert mid-gap and re-acquires at the far end (REQ-NAV-064, REQ-NAV-065,
# REQ-NAV-066). Without the second config nothing gates the freeze on data
# with an independent truth.
#
# E_gnss_delay fuses GNSS fixes arriving 500 ms after their time of validity
# (history-anchored delayed fusion) at 2 Hz on a drone climb/circle/descent.
SIMULATED_C_ONLY := datasets/simulated/A_ideal \
                    datasets/simulated/B_drone \
                    datasets/simulated/B_drone/config_coasting.yaml \
                    datasets/simulated/E_gnss_delay

# Part of `make test` (the default stability gate): the C harness always
# runs (pure C, committed data). check_simulated.py runs additionally when
# $(PYTHON) + PyYAML + numpy are available (gracefully skipped otherwise, like
# the pytest target). numpy is pulled in transitively via replay.py ->
# geodetic_toolbox.py, so it is checked here too, not just yaml. The Python
# side stays optional for the C-only workflow.
simulated: $(REPLAY)
	@set -e; \
	for d in $(SIMULATED_DATASETS) $(SIMULATED_C_ONLY); do \
	    echo "=== replay.c: $$d ==="; \
	    $(RUN)$(REPLAY) $$d; \
	done; \
	if $(PYTHON) -c "import yaml, numpy" >/dev/null 2>&1; then \
	    $(MAKE) --no-print-directory pylib; \
	    for d in $(SIMULATED_DATASETS); do \
	        echo "=== check_simulated.py: $$d ==="; \
	        $(PYTHON) datasets/check_simulated.py $$d; \
	    done; \
	    echo "simulated: all datasets passed (replay.c + check_simulated.py)"; \
	else \
	    echo "simulated: replay.c passed; check_simulated.py SKIPPED (no python/PyYAML/numpy)"; \
	fi

# --- Crazyflie regression datasets (Lighthouse ground truth) -----
# `make crazyflie` gates ins on real Crazyflie captures whose ground truth
# comes from an Lighthouse system (cm-accurate reference)
CRAZYFLIE_DATASETS := datasets/crazyflie/dead_reckoning \
                      datasets/crazyflie/motors_off_idle_ground \
                      datasets/crazyflie/motors_off_meandering \
                      datasets/crazyflie/motors_off_automotive_slow \
                      datasets/crazyflie/motors_off_aggressive \
                      datasets/crazyflie/motors_off_time_delay_200_ms \
                      datasets/crazyflie/baro_alt_test

crazyflie: $(REPLAY)
	@set -e; \
	for d in $(CRAZYFLIE_DATASETS); do \
	    echo "=== replay.c: $$d ==="; \
	    $(RUN)$(REPLAY) $$d; \
	done; \
	echo "crazyflie: all datasets passed (replay.c)"

# Every platform's shared-library extension the binding could have been
# built as (.dll/.so/.dylib), not just this platform's $(PYLIB)/$(SO): a
# tree built natively on Windows and also via WSL/Linux (or macOS) leaves
# the other platform's artifact sitting next to it, and a plain $(PYLIB)
# clean would never touch it.
PYLIB_ALL_SO := python/INSLIB/libINSLIB.dll python/INSLIB/libINSLIB.so python/INSLIB/libINSLIB.dylib

clean:
ifneq (,$(findstring del,$(RM)))
	-if exist $(BUILD_DIR) rmdir /s /q $(BUILD_DIR)
# del treats "/" as a switch marker, so "python/INSLIB/lib...dll" is parsed
# as an (unrecognized) option -- convert to backslashes first. (Only when
# $(RM) is actually cmd.exe's del; rm -f under Git Bash's sh is fine as-is.)
	-$(RM) $(subst /,\,$(PYLIB_ALL_SO))
else
	-$(RM) -r $(BUILD_DIR)
	-$(RM) $(PYLIB_ALL_SO)
endif
ifneq ($(OS),Windows_NT)
	-$(RM) -r $(COV_DIR)
endif

# --- Coverage (gcov + lcov, Linux only) -------------------------------------
#
# Builds separate, instrumented copies of the test binaries under coverage/
# (object files mirror the source tree under coverage/obj/, so files aren't
# built into the normal $(TEST_CORE)/$(TEST_MATH) above), runs them, then
# turns the resulting .gcda/.gcno files into an lcov HTML report.
#
# Requires gcov, lcov and genhtml (Ubuntu/Debian: apt install lcov).

COV_DIR    := coverage
COV_OBJDIR := $(COV_DIR)/obj
# The backend tests build the same backend sources as the filter tests,
# but with different flags ($(LINALG_TEST_FLAGS)), so they need their own
# object tree -- a shared object would silently take whichever flags make
# happened to build it with first.
COV_LINALG_OBJDIR := $(COV_DIR)/obj-linalg
# -MMD -MP: per-object header dependency files (coverage/obj/**/*.d, included
# below), so a changed header invalidates every coverage .o that included it.
# The full INFO ceiling is pinned so the LOG_* call sites stay compiled in
# and measured, independent of log.h's (lower) default.
COV_CFLAGS := $(HARNESS_CFLAGS) $(TEST_LOG_INFO_CFLAGS) -O0 -g --coverage -MMD -MP

# Branch coverage: the --rc option was renamed in lcov 2.x
# (1.x: lcov_branch_coverage, 2.x: branch_coverage) -- with the wrong
# name the setting is silently ignored and the report has no branch
# data. Pick by installed major version.
#
# coverage is POSIX/Linux-only (see `make coverage` doc above), but these
# $(shell ...) calls are plain variable assignments, so GNU make evaluates
# them while *parsing* the Makefile -- for every goal, including `clean` on
# Windows, where awk/sed/[ are not on PATH. Guard the whole block so a
# Windows invocation never shells out to POSIX-only tools.
ifneq ($(OS),Windows_NT)
LCOV_VERSION_MAJOR := $(shell lcov --version 2>/dev/null | sed -n 's/.*version \([0-9]*\).*/\1/p')
ifeq ($(LCOV_VERSION_MAJOR),1)
LCOV_BRANCH_RC := --rc lcov_branch_coverage=1
else
LCOV_BRANCH_RC := --rc branch_coverage=1
endif

# MC/DC (modified condition/decision coverage) needs gcc's
# -fcondition-coverage. Only enable it for gcc >= 14.2, so older gcc
# builds still produce a plain line/branch coverage report.
GCC_VERSION_NUM := $(shell $(CC) -dumpfullversion | awk -F. '{printf "%d%02d%02d", $$1, $$2, $$3}')
MCDC_SUPPORTED  := $(shell [ $(GCC_VERSION_NUM) -ge 140200 ] && echo 1)
ifeq ($(MCDC_SUPPORTED),1)
COV_CFLAGS  += -fcondition-coverage
LCOV_MCDC   := --mcdc-coverage
else
LCOV_MCDC   :=
endif
endif

COV_TEST_CORE   := $(COV_DIR)/test_core
COV_TEST_MATH   := $(COV_DIR)/test_math
COV_TEST_AHRS   := $(COV_DIR)/test_ahrs
COV_TEST_BARO   := $(COV_DIR)/test_baro
COV_TEST_LOG    := $(COV_DIR)/test_log
COV_TEST_CFG    := $(COV_DIR)/test_cfg
COV_TEST_LINALG := $(COV_DIR)/test_linalg

# See HAVE_EMBEDDED above: coverage for test_cfg needs embedded/, which is
# internal-only and absent in the public repo/CI.
ifneq ($(HAVE_EMBEDDED),)
COV_ALL_TEST_CFG := $(COV_TEST_CFG)
else
COV_ALL_TEST_CFG :=
endif

COV_CORE_OBJ   := $(addprefix $(COV_OBJDIR)/,$(NAV_SRC:.c=.o) $(KFCORE_SRC:.c=.o) \
                                             tests/test_ins_core.o)
COV_MATH_OBJ   := $(addprefix $(COV_OBJDIR)/,$(MATH_SRC:.c=.o) $(KFCORE_SRC_MATH:.c=.o) \
                                             tests/test_ins_math.o)
COV_AHRS_OBJ   := $(addprefix $(COV_OBJDIR)/,$(SUITE_SRC:.c=.o) $(KFCORE_SRC:.c=.o) \
                                             tests/test_ahrs.o)
COV_BARO_OBJ   := $(addprefix $(COV_OBJDIR)/,$(SUITE_SRC:.c=.o) $(KFCORE_SRC:.c=.o) \
                                             tests/test_baro.o)
COV_LOG_OBJ    := $(addprefix $(COV_OBJDIR)/,src/log.o tests/test_log.o)
COV_CFG_OBJ    := $(addprefix $(COV_OBJDIR)/,$(FW_CFG_SRC:.c=.o) tests/test_cfg.o)
COV_LINALG_OBJ := $(addprefix $(COV_LINALG_OBJDIR)/,$(LINALG_TEST_SRC:.c=.o))

# Pull in the per-object dependency files -MMD -MP generates next to each
# .o (same name, .d suffix). -include: silently ignored when a .d does not
# exist yet (first build), unlike include.
COV_DEPS := $(COV_CORE_OBJ:.o=.d) $(COV_MATH_OBJ:.o=.d) $(COV_AHRS_OBJ:.o=.d) \
            $(COV_BARO_OBJ:.o=.d) $(COV_LOG_OBJ:.o=.d) $(COV_CFG_OBJ:.o=.d) \
            $(COV_LINALG_OBJ:.o=.d)
-include $(COV_DEPS)

# The firmware config store builds against embedded/stm32f429/Core/Inc,
# not against src/ - see $(TEST_CFG).
$(COV_CFG_OBJ): INCLUDES := $(FW_INCLUDES)

$(COV_LINALG_OBJ): COV_CFLAGS += $(LINALG_TEST_FLAGS)

$(COV_OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(COV_CFLAGS) $(INCLUDES) -c $< -o $@

$(COV_LINALG_OBJDIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(COV_CFLAGS) $(INCLUDES) -c $< -o $@

# Link from the instrumented objects above. Note $^ (not
# $(filter %.c,$^) as in the non-coverage rules): the prerequisites here
# are .o files, so filtering for %.c leaves the linker with no input at
# all ("undefined reference to `main'").
$(COV_TEST_CORE): $(COV_CORE_OBJ)
	$(CC) $(COV_CFLAGS) $^ $(LDLIBS) -o $@

$(COV_TEST_MATH): $(COV_MATH_OBJ)
	$(CC) $(COV_CFLAGS) $^ $(LDLIBS) -o $@

$(COV_TEST_AHRS): $(COV_AHRS_OBJ)
	$(CC) $(COV_CFLAGS) $^ $(LDLIBS) -o $@

$(COV_TEST_BARO): $(COV_BARO_OBJ)
	$(CC) $(COV_CFLAGS) $^ $(LDLIBS) -o $@

$(COV_TEST_LOG): $(COV_LOG_OBJ)
	$(CC) $(COV_CFLAGS) $^ $(LDLIBS) -o $@

$(COV_TEST_CFG): $(COV_CFG_OBJ)
	$(CC) $(COV_CFLAGS) $^ $(LDLIBS) -o $@

$(COV_TEST_LINALG): $(COV_LINALG_OBJ)
	$(CC) $(COV_CFLAGS) $^ $(LDLIBS) -o $@

ifeq ($(OS),Windows_NT)
coverage coverage-clean:
	@echo "make coverage is Linux-only (needs gcov/lcov/genhtml)." && exit 1
else
coverage: $(COV_TEST_CORE) $(COV_TEST_MATH) $(COV_TEST_AHRS) $(COV_TEST_BARO) \
          $(COV_TEST_LOG) $(COV_ALL_TEST_CFG) $(COV_TEST_LINALG)
	@# Drop coverage artifacts of renamed/deleted sources: their stale
	@# .gcno/.gcda would otherwise feed lcov/genhtml dead source paths
	@# ("genhtml: ERROR: cannot read ...").
	@for d in $(COV_OBJDIR) $(COV_LINALG_OBJDIR); do \
	    find "$$d" -name '*.gcno' | while read -r g; do \
	        rel=$${g#$$d/}; \
	        test -f "$${rel%.gcno}.c" || \
	            rm -f "$${g%.gcno}.gcno" "$${g%.gcno}.gcda" "$${g%.gcno}.o"; \
	    done; \
	done
	./$(COV_TEST_CORE)
	./$(COV_TEST_MATH)
	./$(COV_TEST_AHRS)
	./$(COV_TEST_BARO)
	./$(COV_TEST_LOG)
ifneq ($(HAVE_EMBEDDED),)
	./$(COV_TEST_CFG)
else
	@echo "test_cfg coverage: skipped, embedded/ not present (public repo)"
endif
	./$(COV_TEST_LINALG)
	lcov --capture --directory $(COV_OBJDIR) --directory $(COV_LINALG_OBJDIR) \
	     --output-file $(COV_DIR)/coverage.info \
	     $(LCOV_BRANCH_RC) $(LCOV_MCDC)
	@# Exclude test/benchmark harness sources themselves, no coverage.
	lcov --remove $(COV_DIR)/coverage.info '/usr/*' '*/tests/*' \
	     --ignore-errors unused \
	     --output-file $(COV_DIR)/coverage.info $(LCOV_BRANCH_RC) $(LCOV_MCDC)
	genhtml $(COV_DIR)/coverage.info --output-directory $(COV_DIR)/html \
	        --branch-coverage $(LCOV_MCDC)
	@echo "Coverage report: $(COV_DIR)/html/index.html"
	@# Core library only (src/): the >90% coverage claim (readme.md) is
	@# about the released library, not embedded/ (reference board
	@# firmware, not part of the public release), which drags the combined
	@# number above from the genhtml summary. Report src/ on its own so
	@# the two don't get conflated.
	lcov --extract $(COV_DIR)/coverage.info '*/src/*.c' \
	     --ignore-errors unused \
	     --output-file $(COV_DIR)/coverage-core.info $(LCOV_BRANCH_RC) $(LCOV_MCDC)
	@echo "==== src/ (core library) coverage ===="
	lcov --summary $(COV_DIR)/coverage-core.info $(LCOV_BRANCH_RC) $(LCOV_MCDC)

coverage-clean:
	$(RM) -r $(COV_DIR)

# Refresh the "Test coverage" block in readme.md from coverage-core.info's
# machine-readable LF/LH/BRF/BRH/MCF/MCH fields (scripts/
# update_readme_coverage.sh) - release process step 4 in CLAUDE.md.
readme-coverage: coverage
	scripts/update_readme_coverage.sh
endif

# --- Aggregate check (tests + reqs + format + static analysis + stack +
#     doxygen + coverage) -----------------------------------------------------
# Runs every gate independently, one failure doesn't stop the others.
# Prints a pass/fail summary at the end. exits 1 if anything failed.
# POSIX only (coverage is Linux-only).
ifeq ($(OS),Windows_NT)
check-all:
	@echo "make check-all is POSIX-only (coverage needs gcov/lcov/genhtml)." && exit 1
else
check-all:
	@log=$$(mktemp); \
	failed=0; \
	run() { \
	    name="$$1"; shift; \
	    echo "=== $$name ==="; \
	    if "$$@"; then \
	        echo "  ok    $$name" >> "$$log"; \
	    else \
	        echo "  FAIL  $$name" >> "$$log"; \
	        failed=1; \
	    fi; \
	    echo; \
	}; \
	run "tests"        $(MAKE) test; \
	run "requirements" $(MAKE) reqs; \
	run "clang-format" $(MAKE) format-check; \
	run "cppcheck"     $(MAKE) cppcheck; \
	run "clang-tidy"   $(MAKE) clang-tidy; \
	run "stack"        $(MAKE) stack; \
	run "doxygen"      bash -c 'set -o pipefail; $(MAKE) doxygen 2>&1 | tee /tmp/ins-check-all-doxygen.log; mst=$$?; ! grep -q "warning:" /tmp/ins-check-all-doxygen.log; gst=$$?; [ "$$mst" -eq 0 ] && [ "$$gst" -eq 0 ]'; \
	run "coverage"     $(MAKE) coverage; \
	echo "==== check-all summary ===="; \
	cat "$$log"; \
	rm -f "$$log"; \
	exit $$failed
endif

# --- Everything check-all doesn't cover (release process step 3) -----------
# check-all's "tests" gate already runs `make test`, whose last step
# replays the real datasets (datasets-fog/kfgins/tunnel/tunnel-nhc/
# tunnel-odometry/pedestrian) against ground truth, so this does not call
# `datasets` again. Adds the sanitizer build (ASan/UBSan) and the Python
# binding's test suite, both deliberately outside check-all/`make test` (see
# their own target comments), plus the STM32 target's cross-compiled stack
# analysis, best-effort: skipped without embedded/ (public repo) or an ARM
# toolchain (embedded/stm32f429/config.mk). Still leaves out `make doc`
# (needs LaTeX, only required when doc/*.tex changed) and the public-repo
# export (release process steps 5 and 7) - those stay manual.
# POSIX only, same reason as check-all/test-asan.
ifeq ($(OS),Windows_NT)
release-check:
	@echo "make release-check is POSIX-only (see check-all/test-asan)." && exit 1
else
release-check:
	@log=$$(mktemp); \
	failed=0; \
	run() { \
	    name="$$1"; shift; \
	    echo "=== $$name ==="; \
	    if "$$@"; then \
	        echo "  ok    $$name" >> "$$log"; \
	    else \
	        echo "  FAIL  $$name" >> "$$log"; \
	        failed=1; \
	    fi; \
	    echo; \
	}; \
	run "check-all" $(MAKE) check-all; \
	run "test-asan" $(MAKE) test-asan; \
	run "pytest"    $(MAKE) pytest; \
	if [ -n "$(HAVE_EMBEDDED)" ] && [ -f embedded/stm32f429/config.mk ]; then \
	    run "arm-stack" $(MAKE) -C embedded/stm32f429 stack; \
	else \
	    echo "=== arm-stack ==="; \
	    echo "skipped, embedded/ or embedded/stm32f429/config.mk not present"; \
	    echo "  skip  arm-stack" >> "$$log"; \
	    echo; \
	fi; \
	echo "==== release-check summary ===="; \
	cat "$$log"; \
	rm -f "$$log"; \
	exit $$failed
endif
