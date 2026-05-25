#!/bin/bash
# ============================================================
# build_and_test.sh — DRGS 构建与测试脚本
#
# 用法:
#   ./scripts/build_and_test.sh            # 完整构建 + 测试
#   ./scripts/build_and_test.sh --quick    # 只编译，不测试
#   ./scripts/build_and_test.sh --test     # 只运行测试
#   ./scripts/build_and_test.sh --coverage # 构建 + 测试 + 覆盖率
# ============================================================

set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "$SCRIPT_DIR"

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

log_info()  { echo -e "${BLUE}[INFO]${NC} $1"; }
log_ok()    { echo -e "${GREEN}[OK]${NC} $1"; }
log_warn()  { echo -e "${YELLOW}[WARN]${NC} $1"; }
log_err()   { echo -e "${RED}[ERROR]${NC} $1"; }

# ============================================================
# 1. 检查环境
# ============================================================
check_env() {
    log_info "Checking environment..."

    if ! command -v catkin_make &> /dev/null; then
        log_err "catkin_make not found. Have you sourced ROS setup?"
        log_err "  source /opt/ros/noetic/setup.bash"
        exit 1
    fi

    if [ -z "${ROS_DISTRO:-}" ]; then
        log_warn "ROS_DISTRO not set, trying to source..."
        if [ -f /opt/ros/noetic/setup.bash ]; then
            source /opt/ros/noetic/setup.bash
        elif [ -f /opt/ros/melodic/setup.bash ]; then
            source /opt/ros/melodic/setup.bash
        else
            log_err "No ROS installation found"
            exit 1
        fi
    fi

    log_ok "ROS distribution: ${ROS_DISTRO}"
    log_ok "Workspace: ${SCRIPT_DIR}"
}

# ============================================================
# 2. 构建
# ============================================================
do_build() {
    log_info "Building DRGS..."
    
    BUILD_DIR="${SCRIPT_DIR}/build"
    mkdir -p "$BUILD_DIR"

    cd "$BUILD_DIR"
    
    log_info "Running cmake..."
    cmake "${SCRIPT_DIR}" \
        -DCMAKE_BUILD_TYPE=Release \
        -DDRGS_BUILD_TESTS=ON \
        -DDRGS_BUILD_BAXTER=ON \
        -DDRGS_BUILD_UR5=ON \
        -DDRGS_USE_TRACIK=OFF \
        2>&1 | tee "${BUILD_DIR}/cmake.log"

    log_info "Running make (parallel=${PARALLEL:-$(nproc)})..."
    make -j"${PARALLEL:-$(nproc)}" 2>&1 | tee "${BUILD_DIR}/make.log"

    log_ok "Build complete"
}

# ============================================================
# 3. 运行测试
# ============================================================
do_test() {
    log_info "Running unit tests..."
    
    BUILD_DIR="${SCRIPT_DIR}/build"
    TEST_REPORT="${BUILD_DIR}/test_report.txt"

    cd "$BUILD_DIR"

    # 执行所有 GTest 测试
    if command -v ctest &> /dev/null; then
        ctest --output-on-failure -V 2>&1 | tee "$TEST_REPORT"
    else
        # 手工逐个运行
        for test_bin in bin/test_* tests/test_*; do
            if [ -x "$test_bin" ]; then
                echo ""
                log_info "Running $(basename $test_bin)..."
                "$test_bin" 2>&1 | tee -a "$TEST_REPORT"
            fi
        done
    fi

    log_ok "All tests completed. Report: ${TEST_REPORT}"

    # 提取关键指标
    echo ""
    echo -e "${GREEN}========================================"
    echo "  DRGS 关键评估指标摘要"
    echo "========================================${NC}"
    grep -E "(avg:|thrpt:|Speedup:|Average:|PASSED|FAILED|End-to-End|Registry Creation|LockFree)" "$TEST_REPORT" || true
}

# ============================================================
# 4. 代码覆盖率
# ============================================================
do_coverage() {
    log_info "Generating coverage report..."
    
    BUILD_DIR="${SCRIPT_DIR}/build"
    
    # 运行测试（带覆盖率）
    cd "$BUILD_DIR"
    cmake "${SCRIPT_DIR}" -DDRGS_COVERAGE=ON
    make -j"${PARALLEL:-$(nproc)}"
    ctest --output-on-failure

    # 生成 lcov 报告
    lcov --capture --directory . --output-file coverage.info 2>/dev/null || {
        log_warn "lcov not installed, skipping coverage report"
        return
    }
    lcov --remove coverage.info '/usr/*' '*/tests/*' '*/gtest/*' --output-file coverage_filtered.info
    genhtml coverage_filtered.info --output-directory coverage_report 2>/dev/null || true

    log_ok "Coverage report: ${BUILD_DIR}/coverage_report/index.html"
}

# ============================================================
# 5. 清理
# ============================================================
do_clean() {
    log_info "Cleaning build directory..."
    rm -rf "${SCRIPT_DIR}/build"
    log_ok "Clean complete"
}

# ============================================================
# Main
# ============================================================
case "${1:-}" in
    --quick)
        check_env
        do_build
        ;;
    --test)
        check_env
        do_test
        ;;
    --coverage)
        check_env
        do_build
        do_test
        do_coverage
        ;;
    --clean)
        do_clean
        ;;
    *)
        check_env
        do_clean
        do_build
        do_test
        ;;
esac

echo ""
log_ok "DRGS build system ready. Exit code: $?"
