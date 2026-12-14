#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
case $# in 3) ;; *) echo "usage: verify.sh FIXTURE CLEARPATH_REPLAY SCRATCH" >&2; exit 2;; esac
fixture=$(realpath "$1")
exe=$(realpath "$2")
scratch=$(realpath -m "$3")
test ! -e "$scratch"
mkdir -p "$scratch"
(cd "$fixture"; sha256sum -c SHA256SUMS)
python3 -m unittest discover -s "$here" -p test_jackal_wheel_fault.py
for x in a b; do python3 "$here/jackal_wheel_fault.py" "$fixture" "$exe" "$scratch/$x"; done
cmp "$scratch"/{a,b}/report.json
sha256sum "$scratch/a/report.json"
