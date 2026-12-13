#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
#
# debian/build.sh [OUT]: build the Debian packages (architecture all) of the
# committed HEAD in a throwaway debian:forky container, into OUT (default
# ../scp-firmware-deb). Uncommitted changes are not part of the build.
#
# The version is <project version>+git<commit date UTC, YYYYMMDD.HHMMSS>
# .g<commit>, so every later commit builds a higher version.
set -euo pipefail
cd "$(dirname "$0")/.."
SUITE=${SUITE:-forky}
OUT=$(mkdir -p "${1:-../scp-firmware-deb}" && cd "${1:-../scp-firmware-deb}" && pwd)
fail() { echo "build.sh: $*" >&2; exit 1; }

[ -z "$(git status --porcelain --untracked-files=no)" ] \
	|| echo "build.sh: uncommitted changes are left out, building HEAD" >&2
up=$(make -s version)
[ -n "$up" ] || fail "no VERSION in the Makefile"
stamp=$(TZ=UTC git log -1 --date=format-local:%Y%m%d.%H%M%S --format=%cd HEAD)
rev=$(git rev-parse --short=7 HEAD)
V=$up+git$stamp.g$rev
echo "scp-firmware $V"

W=$(mktemp -d)
trap 'rm -rf "$W"' EXIT
S=$W/scp-firmware-$V
mkdir -p "$S"
git archive HEAD | tar -x -C "$S"

# This build's changelog entry, dated by the commit
branch=$(git rev-parse --abbrev-ref HEAD)
{
	printf 'scp-firmware (%s) %s; urgency=medium\n\n' "$V" "$SUITE"
	printf '  * Build of %s at %s.\n\n' "$branch" "$(git rev-parse HEAD)"
	printf ' -- %s  %s\n\n' "$(sed -n 's/^Maintainer: //p' debian/control)" "$(git log -1 --format=%cD HEAD)"
	cat debian/changelog
} > "$S/debian/changelog"

docker run --rm -e V="$V" -e HUID="$(id -u)" -e HGID="$(id -g)" \
	-v "$W:/b" -v "$OUT:/out" "debian:$SUITE" sh -c '
set -eu
trap "chown -R \$HUID:\$HGID /out /b" EXIT
export DEBIAN_FRONTEND=noninteractive LC_ALL=C.UTF-8
apt-get update -qq > /tmp/apt.log 2>&1 || { tail -20 /tmp/apt.log; exit 1; }
apt-get install -y -qq --no-install-recommends build-essential dpkg-dev fakeroot >> /tmp/apt.log 2>&1 \
	|| { tail -20 /tmp/apt.log; exit 1; }
cd /b/scp-firmware-$V
apt-get build-dep -y --no-install-recommends ./ >> /tmp/apt.log 2>&1 || { tail -40 /tmp/apt.log; exit 1; }
export DEB_BUILD_OPTIONS="noautodbgsym parallel=$(nproc)"
dpkg-buildpackage --build=source,all -us -uc > /b/build.log 2>&1 || { cp /b/build.log /out/failed_build.log; tail -80 /b/build.log; exit 1; }
sha256sum build/lisbon/scp-hub.bin > /b/firmware.sha256
cd /b
cp scp-firmware_$V.dsc scp-firmware_$V.tar.* scp-firmware_$V*.buildinfo /out/
cp tuxling-scp-firmware-*_$V*.deb /out/
cp build.log /out/scp-firmware_${V}_build.log'

cd "$OUT"
deb=tuxling-scp-firmware-lisbon_${V}_all.deb
[ -f "$deb" ] || fail "no $deb"
dpkg-deb -c "$deb" > "$W/contents"
grep -q '/usr/lib/firmware/lisbon/scp-hub.bin$' "$W/contents" || fail "$deb: no scp-hub.bin"
grep -q '/usr/lib/modprobe.d/tuxling-scp-firmware-lisbon.conf$' "$W/contents" || fail "$deb: no modprobe.d file"
sha256sum -- *_"$V"* > SHA256SUMS."$V"
cp SHA256SUMS."$V" SHA256SUMS
echo "firmware: $(cut -d' ' -f1 "$W/firmware.sha256")  lisbon/scp-hub.bin" | tee FIRMWARE
echo "version=$V" > VERSION
cat SHA256SUMS
