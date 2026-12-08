#!/bin/sh
# Local CI: the same checks as .github/workflows/ci.yml, run before every push.
#
#   sh tools/ci.sh
#
# Set CARGO_TARGET_DIR to a short path on Windows (MAX_PATH).
set -eu
export CARGO_TERM_COLOR=never
cd "$(dirname "$0")/.."

step() { printf '\n== %s\n' "$*"; }

step "rustfmt"
cargo fmt --all -- --check

step "build (all examples)"
cargo build --release --workspace --bins


step "clippy"
cargo clippy --workspace --bins --release -- -D warnings
cargo clippy -p embassy-k3 --no-default-features --features am67a-main-r5f -- -D warnings
cargo clippy -p embassy-k3 --no-default-features --features am67a-main-r5f,time-driver-timer2 -- -D warnings

step "docs"
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps -p embassy-k3 -p gemstone-o1

printf '\nci: all checks passed\n'
