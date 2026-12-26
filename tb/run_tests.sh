#!/bin/bash
#=============================================================================
# run_tests.sh - Build and run RTL regression tests and benchmarks
#
# Usage:
#   ./run_tests.sh           # Run all tests
#   ./run_tests.sh regress   # Run only regression tests
#   ./run_tests.sh bench     # Run only benchmarks
#   ./run_tests.sh clean     # Clean build artifacts
#=============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"

# Colors
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

#=============================================================================
# Build function
#=============================================================================
build_tests() {
    echo -e "${YELLOW}Building RTL with Verilator...${NC}"
    
    # Check for Verilator
    if ! command -v verilator &> /dev/null; then
        echo "Error: verilator not found. Please load Verilator module."
        exit 1
    fi
    
    # Clean
    rm -rf obj_dir test_regression test_benchmark
    
    # Build regression test
    echo "Building test_regression..."
    verilator --cc --exe --build \
        -Wno-fatal -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -Wno-CASEINCOMPLETE -Wno-WIDTHEXPAND -Wno-UNOPTFLAT \
        --top-module top \
        -I../rtl \
        ../rtl/rtile_pkg.sv \
        ../rtl/rtile_crdt.sv \
        ../rtl/axi_ram.sv \
        ../rtl/dma_engine.sv \
        ../rtl/pcie_axi_bridge.sv \
        ../rtl/msix_table.sv \
        ../rtl/ddr_test.sv \
        ../rtl/ddr_axi.sv \
        ../rtl/ddr4_ctrl.sv \
        ../rtl/top.sv \
        ../rtl/pcie_sniffer.sv \
        ../rtl/axi_sniffer.sv \
        test_regression.cpp \
        -CFLAGS "-std=c++17 -O2" \
        -o test_regression
    mv obj_dir/test_regression .
    
    # Build benchmark
    echo "Building test_benchmark..."
    rm -rf obj_dir
    verilator --cc --exe --build \
        -Wno-fatal -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -Wno-CASEINCOMPLETE -Wno-WIDTHEXPAND -Wno-UNOPTFLAT \
        --top-module top \
        -I../rtl \
        ../rtl/rtile_pkg.sv \
        ../rtl/rtile_crdt.sv \
        ../rtl/axi_ram.sv \
        ../rtl/dma_engine.sv \
        ../rtl/pcie_axi_bridge.sv \
        ../rtl/msix_table.sv \
        ../rtl/ddr_test.sv \
        ../rtl/ddr_axi.sv \
        ../rtl/ddr4_ctrl.sv \
        ../rtl/top.sv \
        ../rtl/pcie_sniffer.sv \
        ../rtl/axi_sniffer.sv \
        test_benchmark.cpp \
        -CFLAGS "-std=c++17 -O2" \
        -o test_benchmark
    mv obj_dir/test_benchmark .
    
    echo -e "${GREEN}Build complete${NC}"
}

#=============================================================================
# Run regression tests
#=============================================================================
run_regression() {
    echo ""
    echo -e "${YELLOW}Running Regression Tests...${NC}"
    echo ""
    
    if [ ! -f test_regression ]; then
        build_tests
    fi
    
    ./test_regression
    return $?
}

#=============================================================================
# Run benchmarks
#=============================================================================
run_benchmarks() {
    echo ""
    echo -e "${YELLOW}Running Benchmarks...${NC}"
    echo ""
    
    if [ ! -f test_benchmark ]; then
        build_tests
    fi
    
    ./test_benchmark
}

#=============================================================================
# Clean
#=============================================================================
clean() {
    echo "Cleaning..."
    rm -rf obj_dir
    rm -f test_regression test_benchmark
    echo "Clean complete"
}

#=============================================================================
# Main
#=============================================================================
case "${1:-all}" in
    all)
        build_tests
        run_regression
        REGRESS_RESULT=$?
        run_benchmarks
        exit $REGRESS_RESULT
        ;;
    regress|regression)
        build_tests
        run_regression
        ;;
    bench|benchmark)
        build_tests
        run_benchmarks
        ;;
    build)
        build_tests
        ;;
    clean)
        clean
        ;;
    *)
        echo "Usage: $0 [all|regress|bench|build|clean]"
        exit 1
        ;;
esac
