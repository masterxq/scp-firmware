#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
#
# tests/sensors/run.sh [tree]
#
# Runs the test benches of the sensor drivers and the SPI driver (make
# sensor-test). With another source tree of this repository, its drivers run in
# the same benches and the bus writes of a run without errors are compared.
set -eu
cd "$(dirname "$0")/../.."
OUT=${OUT:-build}
bench() {
	make -s sensor-benches TREE="$1" OUT="$2"
	"$2/spi-bench" || ret=1
	"$2/sensor-bench" || ret=1
}
ret=0
bench . "$OUT"
[ $# -gt 0 ] || exit $ret
new=$ret
echo "== $1"
bench "$1" "$OUT/other"
"$OUT/sensor-bench" trace > "$OUT/trace"
"$OUT/other/sensor-bench" trace > "$OUT/other/trace"
cmp "$OUT/trace" "$OUT/other/trace" && echo "bus writes without errors: the same ($(wc -l < "$OUT/trace"))" || new=1
exit $new
