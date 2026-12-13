#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
#
# tests/gestures/run.sh <recording.csv> ...
#
# Builds the test bench (make test) and lists for each recording the gestures
# of the firmware that ran during the recording ("fw") next to the detections
# of board/lisbon/gesture.c at the rates it requests ("own") and with every
# sample of the recording ("own-all"), sorted by time.
set -eu
cd "$(dirname "$0")/../.."
make -s test
B=${OUT:-build}/gesture-bench
for f in "$@"; do
	echo "== $(basename "$f")"
	{
		"$B" "$f" both | sed 's/^own /own     /'
		"$B" "$f" both all | grep '^own' | sed 's/^own /own-all /'
	} | sort -s -k2,2n
done
