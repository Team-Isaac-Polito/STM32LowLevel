#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
common="-std=c++17 -O2 -Wall -Wextra -Wpedantic -Itests/dma_fsm -ILib/DynamixelLL -ILib/DynamixelDMA -ICore/Inc -IInc -ILib/CanWrapper"
c++ $common tests/dma_fsm/test.cpp Lib/DynamixelLL/DynamixelLL.cpp -o "$out/protocol"
"$out/protocol"
for module in MK2_MOD1 MK2_MOD2 MK2_MOD3; do
    c++ $common -DTEST_CONTROL -DMODULE_DEFINE="$module" tests/dma_fsm/test.cpp \
        Lib/DynamixelLL/DynamixelLL.cpp Core/Src/DynamixelControl.cpp -o "$out/$module"
    "$out/$module"
done
