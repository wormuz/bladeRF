#!/bin/sh
# Usage: test_sync_rx_discard.sh <build-dir> <out-dir> [parent_sync.c]
# Compiles test_sync_rx_discard.c against the library objects in <build-dir>
# (made by `make libbladerf_shared`) and runs it. With a third argument, that
# file replaces sync.c (e.g. the parent commit's) and the test is built with
# -DUSE_PARENT_FALLBACK.
set -e
here=$(cd "$(dirname "$0")" && pwd)
src=$(cd "$here/../../../../.." && pwd)
bld=$1
out=$2
parent=$3
objdir=$bld/host/libraries/libbladeRF/CMakeFiles/libbladerf_shared.dir
fl=$(sed -n 's/^C_INCLUDES = //p' "$bld/host/libraries/libbladeRF/CMakeFiles/libbladerf_shared.dir/flags.make")
defs="-DHAVE_LIBUSB_GET_VERSION -DLOGGING_ENABLED -DLOG_INCLUDE_FILE_INFO -DNUAND_MODIFICATIONS=1"
mkdir -p "$out"
objs=$(find "$objdir" -name '*.o' ! -name sync.c.o)
extra=
if [ -n "$parent" ]; then
    cc -O1 -w $defs $fl -I"$here" -c "$parent" -o "$out/parent_sync.o"
    extra="$out/parent_sync.o"
    defs="$defs -DUSE_PARENT_FALLBACK"
else
    extra="$objdir/src/streaming/sync.c.o"
fi
cc -O1 -Wall -Wextra -Wno-unused-parameter $defs $fl -I"$here/.." \
    "$here/test_sync_rx_discard.c" $objs $extra \
    -o "$out/test_sync_rx_discard" "$bld/host/output/libad936x.a" -lusb-1.0 -lpthread -lm
"$out/test_sync_rx_discard"
