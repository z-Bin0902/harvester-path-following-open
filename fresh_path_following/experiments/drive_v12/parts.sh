#!/bin/bash
set -e
manifest="$1"
workers="${2:-8}"
here="$(cd "$(dirname "$0")" && pwd)"
export P="${P:-$(cd "$here/../.." && pwd)}"
cd "$here"
run_worker() {
   "${MATLAB_BIN:-matlab}" -singleCompThread -batch "partbatch12(getenv('P'),pwd,'$manifest',$1,$workers)" >"$manifest$1.log" 2>&1 || { tail -14 "$manifest$1.log";return 1; }
   tail -1 "$manifest$1.log"
}
pids=()
for i in $(seq 1 "$workers"); do run_worker "$i" & pids+=($!); done
status=0
for pid in "${pids[@]}"; do wait "$pid" || status=1;done
exit "$status"
