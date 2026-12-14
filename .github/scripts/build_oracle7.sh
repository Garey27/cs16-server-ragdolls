#!/usr/bin/env bash
set -euo pipefail

echo "=== Toolchain info ==="
gcc --version | sed -n '1p'
cmake --version | sed -n '1p'
ninja --version
ldd --version | sed -n '1p'

echo "=== Configure & build 32-bit C++ targets (static libstdc++ & libgcc) ==="
cmake -S . -B build-linux -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE=/work/cmake/32bit-toolchain.cmake \
  -DCMAKE_POSITION_INDEPENDENT_CODE=ON
cmake --build build-linux --parallel

echo "=== Install Rust stable + i686-unknown-linux-gnu inside Oracle Linux 7 (glibc 2.17) ==="
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs \
  | sh -s -- -y --profile minimal --default-toolchain stable -t i686-unknown-linux-gnu
# shellcheck disable=SC1091
source "$HOME/.cargo/env"
rustc --version

echo "=== Build 32-bit libdelirium_physics.so (hybrid standalone Euphoria) ==="
export CC=gcc
export CARGO_TARGET_X86_64_UNKNOWN_LINUX_GNU_LINKER=gcc
export CARGO_TARGET_I686_UNKNOWN_LINUX_GNU_LINKER=gcc
export CARGO_TARGET_I686_UNKNOWN_LINUX_GNU_RUSTFLAGS="-C link-arg=-m32 -C link-arg=-static-libgcc"
cargo build \
  --manifest-path external/Open-Delirium-PlusPlus/Cargo.toml \
  --release \
  --target i686-unknown-linux-gnu \
  -p delirium-sdk \
  --features hybrid

DELIRIUM_SO="external/Open-Delirium-PlusPlus/target/i686-unknown-linux-gnu/release/libdelirium_physics.so"

echo "=== Run headless 32-bit tests inside Oracle Linux 7 ==="
RAGDOLL_DELIRIUM_LIB="/work/${DELIRIUM_SO}" ./build-linux/ragdoll_tests

echo "=== Strip binaries ==="
strip --strip-unneeded build-linux/cs16_ragdolls_mm_i386.so
strip --strip-unneeded build-linux/mdl_slicer_cli
strip --strip-unneeded "${DELIRIUM_SO}"

echo "=== ABI, static-link & GLIBC <= 2.17 verification ==="
file build-linux/cs16_ragdolls_mm_i386.so "${DELIRIUM_SO}"

echo "--- DT_NEEDED cs16_ragdolls_mm_i386.so ---"
readelf -d build-linux/cs16_ragdolls_mm_i386.so | grep '(NEEDED)' || true
ldd build-linux/cs16_ragdolls_mm_i386.so || true
if readelf -d build-linux/cs16_ragdolls_mm_i386.so | grep '(NEEDED)' | grep -E 'libstdc\+\+|libgcc_s'; then
  echo "ERROR: cs16_ragdolls_mm_i386.so dynamically depends on libstdc++ or libgcc_s!"
  exit 1
fi

echo "--- DT_NEEDED libdelirium_physics.so ---"
readelf -d "${DELIRIUM_SO}" | grep '(NEEDED)' || true
ldd "${DELIRIUM_SO}" || true

echo "--- Verify exported Metamod symbols ---"
EXPORTS="$(nm -D --defined-only build-linux/cs16_ragdolls_mm_i386.so)"
for sym in GiveFnptrsToDll Meta_Query Meta_Attach Meta_Detach GetEntityAPI2 GetEntityAPI2_Post GetEngineFunctions GetEngineFunctions_Post; do
  if ! printf '%s\n' "${EXPORTS}" | grep -qE " T ${sym}$"; then
    echo "ERROR: Missing exported Metamod symbol: ${sym}"
    printf '%s\n' "${EXPORTS}"
    exit 1
  fi
done
echo "All 8 Metamod/HLDS symbols exported OK."

echo "--- Verify max GLIBC <= 2.17 and zero GLIBCXX dependencies ---"
for bin in build-linux/cs16_ragdolls_mm_i386.so "${DELIRIUM_SO}"; do
  echo "Checking symbol versions in ${bin}:"
  objdump -T "${bin}" | grep -oE '(GLIBC|GLIBCXX)_[0-9]+(\.[0-9]+)+' | sort -Vu || true
  if objdump -T "${bin}" | grep -qE 'GLIBCXX_'; then
    echo "ERROR: ${bin} requires dynamic GLIBCXX symbols!"
    exit 1
  fi
  BAD_GLIBC="$(objdump -T "${bin}" | grep -oE 'GLIBC_[0-9]+\.[0-9]+' | sort -Vu | awk -F'[._]' '($2 > 2) || ($2 == 2 && $3 > 17) { print }' || true)"
  if [ -n "${BAD_GLIBC}" ]; then
    echo "ERROR: ${bin} requires GLIBC newer than 2.17:"
    printf '%s\n' "${BAD_GLIBC}"
    exit 1
  fi
done
echo "GLIBC <= 2.17 check PASSED."

echo "=== Stage release layout ==="
mkdir -p dist/linux-i386-glibc2.17/cstrike/addons/ragdolls
cp build-linux/cs16_ragdolls_mm_i386.so dist/linux-i386-glibc2.17/cstrike/addons/ragdolls/
cp "${DELIRIUM_SO}" dist/linux-i386-glibc2.17/cstrike/addons/ragdolls/
cp build-linux/mdl_slicer_cli dist/linux-i386-glibc2.17/cstrike/addons/ragdolls/
tar -czf dist/linux-i386-glibc2.17/cs16-ragdolls-linux-i386-glibc2.17.tar.gz \
  -C dist/linux-i386-glibc2.17 cstrike
ls -lh dist/linux-i386-glibc2.17/cstrike/addons/ragdolls/
