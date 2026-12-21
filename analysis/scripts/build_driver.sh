#!/usr/bin/env bash
# Build the CrucibleFEA C++ humanoid hand study driver against the solver library.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SOLVER="${CRUCIBLE_FEA_ROOT:-/Users/ajeet/Projects/Tools/crucible-fea}"
mkdir -p "$ROOT/analysis/bin"
/usr/bin/c++ -O3 -DNDEBUG -std=gnu++20 -arch arm64 -Xclang -fopenmp \
  -DCRUCIBLE_HAS_EIGEN=1 \
  -I"$SOLVER/src" -I/opt/homebrew/include/eigen3 \
  -isystem /opt/homebrew/opt/libomp/include \
  "$ROOT/analysis/src/main_hand_study.cpp" \
  -o "$ROOT/analysis/bin/hand_study" \
  "$SOLVER/build/libcrucible_fea.a" \
  /opt/homebrew/opt/libomp/lib/libomp.dylib
echo "built analysis/bin/hand_study"
