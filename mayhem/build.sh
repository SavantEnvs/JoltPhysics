#!/usr/bin/env bash
#
# mayhem/build.sh — build the JoltPhysics fuzz harnesses and the upstream unit-test suite.
#
# Runs inside the commit image as `mayhem` in /mayhem. Jolt's core library (Jolt/) has no external
# dependencies, so instead of driving Build/CMakeLists.txt (which defaults to -Werror, IPO and its own
# CMAKE_CXX_FLAGS_RELEASE, and probes for Vulkan/DX12) every Jolt/**/*.cpp is compiled directly, twice:
#   build-fuzz/          with $SANITIZER_FLAGS $DEBUG_FLAGS  -> libJolt.a for the deserializer harnesses
#   build-fuzz-asserts/  the same plus -DJPH_ENABLE_ASSERTS  -> libJolt.a for the API harnesses
#   build-tests/  with normal flags (-O2)             -> libJolt.a + UnitTests (the test.sh oracle)
# Both builds use the same feature defines as upstream's default CMake Release config
# (object stream + debug renderer + profiler), with no CPU-specific instruction sets (SSE2 baseline).
# Re-runnable and offline: it only reads the checkout; outputs live in gitignored mayhem/build-*/.
set -euo pipefail

[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH

: "${SANITIZER_FLAGS=-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer}"
: "${DEBUG_FLAGS:=-g -gdwarf-3}"
: "${CC:=clang}" ; : "${CXX:=clang++}" ; : "${LIB_FUZZING_ENGINE:=-fsanitize=fuzzer}"
: "${MAYHEM_JOBS:=$(nproc)}"
: "${COVERAGE_FLAGS=}"
: "${SRC:=/mayhem}"
export SANITIZER_FLAGS DEBUG_FLAGS CC CXX LIB_FUZZING_ENGINE MAYHEM_JOBS COVERAGE_FLAGS SRC

cd "$SRC"

# JPH_DISABLE_TEMP_ALLOCATOR / JPH_DISABLE_CUSTOM_ALLOCATOR: upstream's ReleaseASAN config (Jolt/Jolt.cmake),
# "used mainly to allow ASAN to do its job" (Build/README.md). Library, harnesses and tests must share
# these defines: RegisterTypes() aborts on mismatched feature bits.
JPH_DEFINES="-DJPH_OBJECT_STREAM -DJPH_DEBUG_RENDERER -DJPH_PROFILE_ENABLED -DJPH_DISABLE_TEMP_ALLOCATOR -DJPH_DISABLE_CUSTOM_ALLOCATOR"
COMMON_CXXFLAGS="-std=c++17 -I$SRC -pthread $JPH_DEFINES"

# compile_tree <out dir> <flags> <source files...>: one object per source, in parallel.
compile_tree() {
	local out="$1" flags="$2"; shift 2
	mkdir -p "$out/obj"
	printf '%s\n' "$@" | xargs -P "$MAYHEM_JOBS" -I{} sh -c '
		src="$1"; out="$2"; flags="$3"
		obj="$out/obj/$(printf "%s" "$src" | tr "/." "__").o"
		exec $CXX $flags -c "$src" -o "$obj"
	' _ {} "$out" "$flags"
}

mapfile -t JOLT_SRCS < <(find Jolt -name '*.cpp' | LC_ALL=C sort)

# 1) Sanitized + instrumented libraries for the fuzz targets.
#  - build-fuzz/: asserts off, for the ObjectStream and playback harnesses. Those formats are documented
#    as trusted data, and Jolt's JPH_ASSERTs there check its own invariants on that data (e.g. RTTI
#    lookups, attribute types), so with asserts on nearly every mutated input would stop at an assert.
#  - build-fuzz-asserts/: -DJPH_ENABLE_ASSERTS, for the API harnesses (shape queries, collide, physics
#    step). Some asserts are the only bounds checks on in-object storage ASan cannot see
#    (StaticArray::push_back / operator[]). The harnesses install an AssertFailed handler that aborts.
#    Asserts change the feature bits (Core.h JPH_VERSION_FEATURE_BIT_11) that RegisterTypes() checks,
#    so a harness is compiled with the same define as the library it links.
FUZZ_DIR="$SRC/mayhem/build-fuzz"
FUZZ_CXXFLAGS="$COMMON_CXXFLAGS -O1 $SANITIZER_FLAGS $DEBUG_FLAGS -fsanitize=fuzzer-no-link"
FUZZ_ASSERT_DIR="$SRC/mayhem/build-fuzz-asserts"
FUZZ_ASSERT_CXXFLAGS="$FUZZ_CXXFLAGS -DJPH_ENABLE_ASSERTS"
for d in "$FUZZ_DIR:$FUZZ_CXXFLAGS" "$FUZZ_ASSERT_DIR:$FUZZ_ASSERT_CXXFLAGS"; do
	dir="${d%%:*}"; flags="${d#*:}"
	rm -rf "$dir/obj" "$dir/libJolt.a"
	compile_tree "$dir" "$flags" "${JOLT_SRCS[@]}"
	ar rcs "$dir/libJolt.a" "$dir"/obj/*.o
done

# 2) Harnesses: libFuzzer binary + standalone reproducer for each.
$CXX $SANITIZER_FLAGS $DEBUG_FLAGS -c "$SRC/mayhem/lsan_off.cc" -o "$FUZZ_DIR/lsan_off.o"
$CC $SANITIZER_FLAGS $DEBUG_FLAGS -c "$STANDALONE_FUZZ_MAIN" -o "$FUZZ_DIR/standalone_main.o"
OUT="$SRC/mayhem/out"; mkdir -p "$OUT"
# <harness>:<library dir>
HARNESSES="fuzz_shape_queries:$FUZZ_ASSERT_DIR fuzz_collide_shapes:$FUZZ_ASSERT_DIR fuzz_physics_step:$FUZZ_ASSERT_DIR
	fuzz_objectstream_scene:$FUZZ_DIR fuzz_objectstream_ragdoll:$FUZZ_DIR fuzz_debug_playback:$FUZZ_DIR"
for e in $HARNESSES; do
	h="${e%%:*}"; lib="${e#*:}"
	if [ "$lib" = "$FUZZ_ASSERT_DIR" ]; then flags="$FUZZ_ASSERT_CXXFLAGS"; else flags="$FUZZ_CXXFLAGS"; fi
	$CXX $flags -c "$SRC/mayhem/harnesses/$h.cpp" -o "$lib/$h.o"
	$CXX $SANITIZER_FLAGS $DEBUG_FLAGS $LIB_FUZZING_ENGINE -pthread \
		"$lib/$h.o" "$FUZZ_DIR/lsan_off.o" "$lib/libJolt.a" -o "$OUT/$h"
	$CXX $SANITIZER_FLAGS $DEBUG_FLAGS -pthread \
		"$lib/$h.o" "$FUZZ_DIR/standalone_main.o" "$FUZZ_DIR/lsan_off.o" "$lib/libJolt.a" -o "$OUT/$h-standalone"
done

# 3) Upstream unit tests (doctest) with normal flags — the functional oracle run by mayhem/test.sh.
TEST_DIR="$SRC/mayhem/build-tests"
TEST_CXXFLAGS="$COMMON_CXXFLAGS -O2 $COVERAGE_FLAGS"
rm -rf "$TEST_DIR/obj" "$TEST_DIR/UnitTests"
mapfile -t TEST_SRCS < <(find UnitTests -name '*.cpp' | LC_ALL=C sort)
compile_tree "$TEST_DIR" "$TEST_CXXFLAGS -IUnitTests" "${JOLT_SRCS[@]}" "${TEST_SRCS[@]}"
$CXX -pthread $COVERAGE_FLAGS "$TEST_DIR"/obj/*.o -o "$TEST_DIR/UnitTests"

echo "build.sh: done"
