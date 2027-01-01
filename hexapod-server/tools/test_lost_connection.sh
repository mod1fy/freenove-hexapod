#!/bin/sh
# Runs the lost-network test in a network namespace of its own, whose loopback
# interface it can switch off. Needs unprivileged user namespaces, but no root.
set -e
cd "$(dirname "$0")/.."
cargo test --no-run --test server
unshare --user --map-root-user --net sh -c \
    'ip link set lo up && cargo test --offline --test server -- --ignored --nocapture lost'
