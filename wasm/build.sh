#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
OUT_DIR="${SCRIPT_DIR}/dist"

mkdir -p "${OUT_DIR}"

# Primary WebAssembly build (CSP-safe embind via DYNAMIC_EXECUTION=0)
em++ -std=c++17 -O3 \
  -I"${ROOT_DIR}/include" \
  "${SCRIPT_DIR}/vf3_wasm.cpp" \
  -o "${OUT_DIR}/vf3.mjs" \
  --bind \
  -sMODULARIZE=1 \
  -sEXPORT_ES6=1 \
  -sEXPORT_NAME=createVF3Module \
  -sALLOW_MEMORY_GROWTH=1 \
  -sENVIRONMENT=web,worker \
  -sINCOMING_MODULE_JS_API=wasmBinary,instantiateWasm,locateFile \
  -sDYNAMIC_EXECUTION=0 \
  -sDISABLE_EXCEPTION_CATCHING=0

# Pure-JS WASM2JS fallback build for strict CSP iframes without 'wasm-unsafe-eval'
em++ -std=c++17 -O3 \
  -I"${ROOT_DIR}/include" \
  "${SCRIPT_DIR}/vf3_wasm.cpp" \
  -o "${OUT_DIR}/vf3_js.mjs" \
  --bind \
  -sWASM=0 \
  -sSINGLE_FILE=1 \
  -sMODULARIZE=1 \
  -sEXPORT_ES6=1 \
  -sEXPORT_NAME=createVF3Module \
  -sALLOW_MEMORY_GROWTH=1 \
  -sENVIRONMENT=web,worker \
  -sINCOMING_MODULE_JS_API=locateFile \
  -sDYNAMIC_EXECUTION=0 \
  -sDISABLE_EXCEPTION_CATCHING=0

cp "${SCRIPT_DIR}/vf3.d.ts" "${OUT_DIR}/vf3.d.ts"
echo "Built ${OUT_DIR}/vf3.mjs, ${OUT_DIR}/vf3.wasm, and ${OUT_DIR}/vf3_js.mjs"
