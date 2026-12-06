#!/usr/bin/env bash
# Builds the crate in each feature set without warnings, then runs the
# engines of `tests/contract.rs` in the sets without `raw`. The crate's own
# tests run with every feature (`cargo test --all-features` at the root).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$here/.."

sets=(
    ""
    "codec"
    "source"
    "sink"
    "sink,sink-cable"
    "source,sink"
    "source,experimental-epr"
    "sink,experimental-epr"
    "source,sink,sink-cable,experimental-epr"
    "source,raw"
    "sink,raw"
    "source,sink,hot-section"
    "source,sink,sim,fake-power,defmt"
)
for set in "${sets[@]}"; do
    echo "== check: ${set:-no features}"
    RUSTFLAGS="-D warnings" cargo check --quiet --manifest-path "$root/Cargo.toml" \
        --lib --no-default-features --features "$set"
done

for set in "" "sink-cable" "experimental-epr" "sink-cable,experimental-epr"; do
    echo "== contract: source, sink${set:+, $set}"
    cargo test --quiet --manifest-path "$here/Cargo.toml" --features "$set"
done
echo "FEATURES OK"
