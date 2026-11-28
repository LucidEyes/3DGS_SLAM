#!/usr/bin/env bash
set -eo pipefail
GS_BENCHMARK_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source "$GS_BENCHMARK_ROOT/deployment/server/env/activate.sh"
cd "$GS_BENCHMARK_ROOT"
exec python -u deployment/server/run/benchmark.py "$@"
