#!/usr/bin/env bash
# Issue 5: repeatable host-only SIL Kit timing experiment.
# Each scenario writes its own raw CSV and analyzed summary/plots.
set -Eeuo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
BUILD_DIR="${BUILD_DIR:-$ROOT/build/robot-simulation}"
LOG_DIR="${TIMING_RESULTS_DIR:-$BUILD_DIR/timing-benchmark-production}"
SILKIT_ROOT="${SILKIT_ROOT:-$HOME/silkit_test/SilKit-5.0.7-ubuntu-24.04-x86_64-gcc/SilKit}"
mkdir -p "$LOG_DIR"

# --flash-only is a compatibility alias: production always uses NOR.
FLASH_ONLY=0
PATH_ONLY=0
INCLUDE_FAULTS=0
NO_PLOTS=0
PATH_RUNS=1
for arg in "$@"; do
    case "$arg" in
        --flash-only) FLASH_ONLY=1 ;;
        --path-only) PATH_ONLY=1 ;;
        --include-faults) INCLUDE_FAULTS=1 ;;
        --no-plots) NO_PLOTS=1 ;;
        --path-runs=*) PATH_RUNS="${arg#--path-runs=}" ;;
        *)
            echo "Usage: bash scripts/benchmarks/run_timing_benchmark.sh [--flash-only|--path-only] [--path-runs=N] [--include-faults] [--no-plots]" >&2
            exit 2 ;;
    esac
done
if ! [[ "$PATH_RUNS" =~ ^[1-9][0-9]*$ ]] || ((PATH_RUNS > 20)); then
    echo "[FAIL] --path-runs must be 1..20" >&2
    exit 2
fi
PLOT_ARGS=()
if ((NO_PLOTS)); then PLOT_ARGS+=(--no-plots); fi

echo "[TIMING] CMake configure"
cmake -S . -B "$BUILD_DIR" -DENABLE_SILKIT=ON -DSILKIT_ROOT="$SILKIT_ROOT"

echo "[TIMING] Building required binaries"
cmake --build "$BUILD_DIR" --target \
    host_timing_trace_test \
    robot_simulation \
    avatar_m_silkit_motor_bank \
    -j "$(nproc)"

echo "[TIMING] Checking recorder and analyzer"
ctest --test-dir "$BUILD_DIR" \
    -R '^(host_timing_trace_test|host_timing_analyzer_test)$' \
    --output-on-failure

run_scenario() {
    local name="$1"
    local test="$2"
    local csv="$LOG_DIR/${name}.csv"
    local analysis_dir="$LOG_DIR/${name}-analysis"
    rm -f "$csv"
    echo "[TIMING] Scenario: $name ($test)"
    HOST_TIMING_CSV="$csv" \
        ctest --test-dir "$BUILD_DIR" \
        -R "^${test}$" \
        --output-on-failure --no-tests=error
    if [[ ! -s "$csv" ]]; then
        echo "[FAIL] Scenario produced no timing CSV: $csv" >&2
        exit 1
    fi
    python3 scripts/analysis/analyze_timing_csv.py "$csv" \
        --output-dir "$analysis_dir" "${PLOT_ARGS[@]}"
    echo "[TIMING] Raw: $csv"
    echo "[TIMING] Summary: $analysis_dir/summary_metrics.csv"
    echo "[TIMING] Report: $analysis_dir/timing_report.md"
}

if ((PATH_ONLY)); then
    # Distinct production-only output names; never overwrite legacy baseline.
    for ((run = 1; run <= PATH_RUNS; ++run)); do
        if ((PATH_RUNS == 1)); then
            scenario=path_diagnostics
        else
            scenario="path_diagnostics_run${run}"
        fi
        run_scenario "$scenario" robot_production_silkit_sequence
    done
    echo "[TIMING] $PATH_RUNS complete production path run(s)."
    exit 0
fi

if ((FLASH_ONLY)); then
    echo "[TIMING] --flash-only: production always uses NOR."
fi
run_scenario production robot_production_silkit_sequence

if ((INCLUDE_FAULTS)); then
    run_scenario flash_cancel robot_flash_cancel
    run_scenario flash_program_fail robot_flash_program_fail
fi

echo "[TIMING] Complete. Host measurements only; no RAM-versus-NOR baseline comparison."
echo "[TIMING] Results directory: $LOG_DIR"
