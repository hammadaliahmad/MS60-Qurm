#!/bin/sh
# Builds ms60fw.js: the MS-60 firmware core (with fixes 1, 3, 4, 5) + the WASM board bridge,
# as one self-contained script (the .wasm is embedded, -sSINGLE_FILE).
# Needs Emscripten (emsdk). Run from this folder.
set -e
FW=${FW:-../../firmware}
OUT=${1:-ms60fw.js}
em++ -O2 -std=c++17 -I$FW/src -I$FW/src/core -I$FW/sim \
  $FW/src/core/*.cpp $FW/sim/sim_world.cpp $FW/sim/gateway.cpp ms60_wasm.cpp \
  -sSINGLE_FILE=1 -sMODULARIZE=1 -sEXPORT_NAME=createMs60Firmware -sENVIRONMENT=web,node \
  -sALLOW_MEMORY_GROWTH=1 -sEXPORTED_RUNTIME_METHODS=UTF8ToString,HEAPF32 \
  -sEXPORTED_FUNCTIONS=_ms60_truth,_ms60_out,_ms60_set_blind,_ms60_reset,_ms60_route_wp,_ms60_route_park,_ms60_route_store,_ms60_boot,_ms60_weather,_ms60_command,_ms60_step,_ms60_mode_name \
  -o "$OUT"
echo "built $OUT ($(wc -c < "$OUT") bytes)"
