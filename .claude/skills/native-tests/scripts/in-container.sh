#!/usr/bin/env bash
# Runs inside the container started by run.sh, with the checkout at /work and the log
# directory at /logs. Builds tests/build as .github/workflows/test.yml does, then runs the
# selected binaries from tests/build (webarkit_test opens ../pinball.jpg).
# Environment: NT_RUN (binaries, CI order), NT_FILTER (gtest filter), NT_CLEAN (1 = fresh build).
set -u
cd /work || exit 1
[ "${NT_CLEAN:-0}" = 1 ] && rm -rf tests/build
mkdir -p tests/build

# CI runs plain `make`; -j only makes the build faster, the binaries are the same.
rc=0
cmake -S tests -B tests/build -DEMSCRIPTEN_COMP=0 > /logs/configure.log 2>&1 &&
  cmake --build tests/build -j"$(nproc)" > /logs/build.log 2>&1 || rc=$?
echo "$rc" > /logs/build.exit
[ "$rc" = 0 ] || exit 0

cd tests/build || exit 1
args=()
[ -n "${NT_FILTER:-}" ] && args=("--gtest_filter=$NT_FILTER")
for b in $NT_RUN; do
  echo "running $b"
  r=0
  "./$b" "${args[@]}" > "/logs/$b.log" 2>&1 || r=$?
  echo "$r" > "/logs/$b.exit"
  # CI chains the binaries with &&, so it stops at the first failure: so does this.
  [ "$r" = 0 ] || break
done
exit 0
