#!/bin/sh
# Run after `make zeroone_x6_hybrid` generates the real uORB headers.
set -eu
root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
cd "$root"
out=build/remote-maintenance-evidence
mkdir -p "$out"
g++ -std=c++14 -Wall -Wextra -Werror -pthread -Isrc -Iplatforms/common/include \
    -Isrc/modules/remote_maintenance \
    -Isrc/modules/mavlink/mavlink/pymavlink/generator/C/include_v2.0 \
    Tools/remote_maintenance/test_core.cpp src/modules/remote_maintenance/Sha256.cpp \
    -o "$out/test_core" > "$out/host-build.log" 2>&1
"$out/test_core" > "$out/core.log" 2>&1
g++ -std=c++14 -Wall -Wextra -Werror -Isrc/modules/remote_maintenance \
    -Isrc/modules/mavlink/mavlink/pymavlink/generator/C/include_v2.0 \
    Tools/remote_maintenance/test_stage.cpp src/modules/remote_maintenance/Sha256.cpp \
    -o "$out/test_stage" >> "$out/host-build.log" 2>&1
"$out/test_stage" > "$out/stage.log" 2>&1
g++ -std=c++14 -Wall -Wextra -Werror -Isrc/modules/remote_maintenance \
    -Isrc/modules/mavlink/mavlink/pymavlink/generator/C/include_v2.0 \
    Tools/remote_maintenance/test_fat_map.cpp src/modules/remote_maintenance/Sha256.cpp \
    -o "$out/test_fat_map" >> "$out/host-build.log" 2>&1
"$out/test_fat_map" > "$out/fat-map.log" 2>&1
g++ -std=c++14 -Wall -Wextra -Werror -D__EXPORT= \
    -Ibuild/zeroone_x6_hybrid -Iplatforms/common -Isrc/modules/remote_maintenance \
    Tools/remote_maintenance/test_admission.cpp -o "$out/test_admission" \
    >> "$out/host-build.log" 2>&1
"$out/test_admission" > "$out/admission.log" 2>&1
python3 -m unittest discover -s Tools/remote_maintenance -p 'test_*.py' > "$out/python.log" 2>&1
python3 -m py_compile Tools/remote_maintenance/nx_client.py Tools/remote_maintenance/nx_update.py \
    Tools/remote_maintenance/provision.py Tools/remote_maintenance/nx_stage.py
printf '%s\n' "Maintenance host tests passed. Evidence: $root/$out"
