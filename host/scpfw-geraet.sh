#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
#
# Device test of the free SCP firmware, run as root on the phone from a
# directory holding scpfw_test.ko and scpfw.bin:
#   1. unload the sensor hub drivers (the remoteproc detaches, core in reset)
#   2. load scpfw_test, boot the image, wait for HELLO
#   3. PING twice one second apart (core cycle counter rate)
#   4. dump the SCP clock control and I2C0 registers as seen from the SCP
#   5. read the MMC5603 product id on SCP I2C0, one measurement, 2 s of
#      periodic samples at about 10 Hz
#   6. reset the core, unload scpfw_test, load the hub driver again and wait
#      for the vendor firmware to report the sensor hub as ready
#
# Usage: scpfw-geraet.sh [layout]   (I2C register layout 1 or 2, default 1)
set -u
L=${1:-1}
D=/sys/kernel/debug/scpfw
R=$(ls -d /sys/bus/platform/devices/10500000.remoteproc/remoteproc/remoteproc* | head -1)

cmd() {
	echo "> $*"
	if echo "$*" > $D/cmd; then cat $D/cmd; else echo "cmd failed"; fi
}

restore() {
	echo "== restore"
	[ -d $D ] && echo halt > $D/ctl
	grep -q '^scpfw_test ' /proc/modules && rmmod scpfw_test
	modprobe lisbon_scp_hub
	modprobe lisbon_scp_iio
	i=0
	while [ $i -lt 30 ]; do
		[ "$(cat $R/state)" = attached ] && \
			journalctl -k --since "@$T0" --no-pager | grep -q "sensor hub ready" && break
		sleep 1
		i=$((i + 1))
	done
	echo "state $(cat $R/state) after ${i}s"
	journalctl -k --since "@$T0" --no-pager | grep -E "scpfw|SCP|sensor hub|remoteproc" | tail -20
	sleep 2
	for d in /sys/bus/iio/devices/iio:device*; do
		case $(cat $d/name) in
		lisbon-scp-accel) echo "accel $(cat $d/in_accel_*_raw | tr '\n' ' ')";;
		lisbon-scp-magn) echo "magn $(cat $d/in_magn_*_raw | tr '\n' ' ')";;
		esac
	done
}

T0=$(date +%s)
echo "== start $(date +%T) layout $L state $(cat $R/state)"
trap restore EXIT

rmmod lisbon_scp_iio lisbon_scp_hub || exit 1
echo "state after hub unload: $(cat $R/state)"
[ "$(cat $R/state)" = detached ] || exit 1

insmod ./scpfw_test.ko || exit 1
cat scpfw.bin > $D/image || exit 1
if ! echo boot > $D/ctl; then
	echo "boot failed"
	cat $D/status
	exit 1
fi
cat $D/status

echo "== ping"
cmd 1
sleep 1
cmd 1

echo "== SCP clock control 0x405c4000..0x405c40ff"
cmd 2 405c4000 40
echo "== SCP I2C0 0x405c5000..0x405c50ff"
cmd 2 405c5000 40
echo "== SCP I2C0 0x405c5f80..0x405c5fff"
cmd 2 405c5f80 20

echo "== MMC5603 product id (expect 0x10)"
cmd 4 0 $L 30 1 1 39
echo "== MMC5603 measurement: id x y z t istat"
cmd 5 0 $L
cmd 5 0 $L

echo "== periodic samples"
c1=$(echo 1 > $D/cmd && cat $D/cmd | awk '{print $6}')
sleep 1
c2=$(echo 1 > $D/cmd && cat $D/cmd | awk '{print $6}')
rate=$(( (0x$c2 - 0x$c1) & 0xffffffff ))
echo "cycles per second (approx.) $rate"
if [ $rate -gt 1000000 ]; then
	cmd 6 $(printf %x $((rate / 10))) 0 $L
	sleep 2
	cmd 6 0 0 $L
	cat $D/samples
fi
cat $D/status
echo "== end firmware test $(date +%T)"
