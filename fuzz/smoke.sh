#!/usr/bin/env bash
#
# Smoke fuzz: every target of this directory at once for a fixed wall-clock
# budget, the workers spread over the targets, then a table per target and
# the artifacts that are new. Exits 1 when a target found something.
#
#   fuzz/smoke.sh --timeout 600 --workers 16
#
# Each run logs to fuzz/smoke-logs/<date-time>/, one file per worker; old
# runs stay there.

set -euo pipefail
shopt -s nullglob

TIMEOUT=60
WORKERS=""
ARCH="x86_64-unknown-linux-gnu"
ONLY=""

usage() {
    cat <<'EOF'
Usage: smoke.sh [--timeout SECONDS] [--workers N] [--only TARGET] [--target TRIPLE]

  -t, --timeout: wall-clock budget in seconds (default 60)
  -w, --workers: libFuzzer processes, spread over the targets round robin
    (default: one per target)
  --only: run this target alone
  --target: rustc target triple (default x86_64-unknown-linux-gnu)
  -h, --help: this help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -t | --timeout) TIMEOUT="${2:?}"; shift 2 ;;
        -w | --workers) WORKERS="${2:?}"; shift 2 ;;
        --only) ONLY="${2:?}"; shift 2 ;;
        --target) ARCH="${2:?}"; shift 2 ;;
        -h | --help) usage; exit 0 ;;
        *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
    esac
done

positive() {
    [[ "$2" =~ ^[0-9]+$ && "$2" -gt 0 ]] || {
        echo "--$1 must be a positive integer" >&2
        exit 2
    }
}
positive timeout "$TIMEOUT"
[[ -z "$WORKERS" ]] || positive workers "$WORKERS"

FUZZ_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$FUZZ_DIR"

cargo +nightly fuzz --help >/dev/null 2>&1 || {
    echo "cargo-fuzz not installed: cargo install cargo-fuzz" >&2
    exit 1
}

if [[ -n "$ONLY" ]]; then
    TARGETS=("$ONLY")
else
    mapfile -t TARGETS < <(cargo +nightly fuzz list)
fi
N=${#TARGETS[@]}
(( N > 0 )) || { echo "no fuzz targets" >&2; exit 1; }
WORKERS="${WORKERS:-$N}"

# libFuzzer flags of a target beyond the defaults.
target_args() {
    case "$1" in
        # One input is a whole source-sink session in virtual time: a few
        # hundred choices, and room for a slow one before it counts as hung.
        # Long inputs from the start: grown slowly, they stayed at ~30 bytes
        # (~10 actions) after 15 minutes.
        source_sink | source_sink_epr | sink_hostile_source) echo "-max_len=512 -len_control=0 -timeout=30" ;;
        *) echo "" ;;
    esac
}

LOGDIR="$FUZZ_DIR/smoke-logs/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$LOGDIR"
ARTDIR="$FUZZ_DIR/artifacts"
mkdir -p "$ARTDIR"

echo "building $N target(s) for $ARCH ..."
for t in "${TARGETS[@]}"; do
    cargo +nightly fuzz build --target "$ARCH" "$t"
done

find "$ARTDIR" -type f | sort >"$LOGDIR/artifacts.before"

trap 'echo; echo "interrupted, stopping the workers ..."; kill 0 2>/dev/null; exit 130' INT TERM

run_one() {
    local target="$1" seconds="$2" worker="$3"
    # shellcheck disable=SC2046
    cargo +nightly fuzz run --target "$ARCH" "$target" -- \
        -max_total_time="$seconds" -print_final_stats=1 $(target_args "$target") \
        >"$LOGDIR/$target.$worker.log" 2>&1 || true
}

if (( WORKERS >= N )); then
    echo "$WORKERS worker(s) over $N target(s), ${TIMEOUT}s, all at once"
    for ((w = 0; w < WORKERS; w++)); do
        run_one "${TARGETS[w % N]}" "$TIMEOUT" "$((w / N + 1))" &
    done
    wait
else
    BATCHES=$(( (N + WORKERS - 1) / WORKERS ))
    PER=$(( TIMEOUT / BATCHES ))
    (( PER >= 1 )) || PER=1
    echo "$WORKERS worker(s) < $N target(s): $BATCHES batch(es), ${PER}s each"
    for ((i = 0; i < N; i += WORKERS)); do
        for ((w = i; w < i + WORKERS && w < N; w++)); do
            run_one "${TARGETS[w]}" "$PER" 1 &
        done
        wait
    done
fi

find "$ARTDIR" -type f | sort >"$LOGDIR/artifacts.after"
mapfile -t NEW < <(comm -13 "$LOGDIR/artifacts.before" "$LOGDIR/artifacts.after")

# 1234567 -> 1.23M
human() {
    awk -v n="$1" 'BEGIN {
        if (n !~ /^[0-9]+$/) { print n; exit }
        split("K M G T", unit, " "); u = 0
        while (n >= 1000 && u < 4) { n /= 1000; u++ }
        if (u == 0) printf "%d\n", n
        else if (n >= 100) printf "%.0f%s\n", n, unit[u]
        else if (n >= 10) printf "%.1f%s\n", n, unit[u]
        else printf "%.2f%s\n", n, unit[u]
    }'
}

# Executions summed over a target's logs (the final stats, else the last
# "#N"), and the best cov, ft and exec/s any worker reached.
target_stats() {
    local logs=("$LOGDIR/$1".*.log)
    (( ${#logs[@]} > 0 )) || { echo "0 0 0 0"; return; }
    awk '
        function done_file() { if (files) execs += final > 0 ? final : counter }
        FNR == 1 { done_file(); files++; final = 0; counter = 0 }
        match($0, /^#[0-9]+/) { v = substr($0, 2, RLENGTH - 1) + 0; if (v > counter) counter = v }
        match($0, /stat::number_of_executed_units: *[0-9]+/) { v = substr($0, RSTART, RLENGTH); sub(/.*: */, "", v); final = v + 0 }
        match($0, /cov: *[0-9]+/) { v = substr($0, RSTART + 4, RLENGTH - 4) + 0; if (v > cov) cov = v }
        match($0, /ft: *[0-9]+/) { v = substr($0, RSTART + 3, RLENGTH - 3) + 0; if (v > ft) ft = v }
        match($0, /exec\/s: *[0-9]+/) { v = substr($0, RSTART + 7, RLENGTH - 7) + 0; if (v > speed) speed = v }
        END { done_file(); printf "%d %d %d %d\n", execs, cov, ft, speed }
    ' "${logs[@]}"
}

new_artifacts() {
    local count=0 file
    for file in "${NEW[@]}"; do
        [[ "$file" == "$ARTDIR/$1/"* ]] && count=$((count + 1))
    done
    echo "$count"
}

WIDTH=12
for t in "${TARGETS[@]}"; do (( ${#t} > WIDTH )) && WIDTH=${#t}; done
ROW="| %-${WIDTH}s | %5s | %8s | %7s | %7s | %7s | %9s |\n"
RULE="$(printf "$ROW" "" "" "" "" "" "" "" | tr ' |' '-+')"

echo
echo "Smoke fuzz, ${TIMEOUT}s, $WORKERS worker(s)"
echo "$RULE"
printf "$ROW" target runs execs cov ft exec/s artifacts
echo "$RULE"
TOTAL_RUNS=0
TOTAL_EXECS=0
for t in "${TARGETS[@]}"; do
    logs=("$LOGDIR/$t".*.log)
    read -r execs cov ft speed < <(target_stats "$t")
    TOTAL_RUNS=$((TOTAL_RUNS + ${#logs[@]}))
    TOTAL_EXECS=$((TOTAL_EXECS + execs))
    printf "$ROW" "$t" "${#logs[@]}" "$(human "$execs")" "$(human "$cov")" \
        "$(human "$ft")" "$(human "$speed")" "$(new_artifacts "$t")"
done
echo "$RULE"
printf "$ROW" TOTAL "$TOTAL_RUNS" "$(human "$TOTAL_EXECS")" - - - "${#NEW[@]}"
echo "$RULE"

echo
echo "logs: $LOGDIR"
if (( ${#NEW[@]} > 0 )); then
    echo "${#NEW[@]} new artifact(s):"
    printf '  %s\n' "${NEW[@]}"
    exit 1
fi
echo "SMOKE OK: $N target(s), no new artifacts"
