#!/usr/bin/env bash
# Compila y ejecuta las pruebas de la logica portable en el PC.
# Compilador: g++/clang++ si existen; si no, zig (pip install ziglang).
set -euo pipefail
cd "$(dirname "$0")"
ROOT=../..

# El protocolo debe ser identico en el dron y en el transmisor.
if ! cmp -s "$ROOT/flight_controller/src/common/protocol.h" "$ROOT/transmitter/src/common/protocol.h"; then
  echo "ERROR: protocol.h difiere entre flight_controller y transmitter"
  exit 1
fi

if command -v g++ >/dev/null; then CXX="g++"
elif command -v clang++ >/dev/null; then CXX="clang++"
else CXX="python -m ziglang c++ -Wno-nullability-completeness"
fi

OUT="${TMPDIR:-/tmp}/drone_host_tests"
$CXX -std=c++17 -O1 -Wall -Wextra -Werror \
  test_main.cpp test_hil.cpp test_alt.cpp "$ROOT"/flight_controller/src/control/*.cpp \
  -o "$OUT" -lm
"$OUT"
