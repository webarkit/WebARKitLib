#!/usr/bin/env bash
# Tests for lib.sh: argument parsing, per-binary summary and exit code, against canned
# gtest output. No Docker. Run: bash .claude/skills/native-tests/scripts/lib.test.sh
set -u
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib.sh
. "$here/lib.sh"

pass=0
fail=0
t() { # t <name> <command...>: one test case, passes when the command succeeds
  local name="$1"; shift
  if ( "$@" ) > "$tmp/out.txt" 2>&1; then pass=$((pass + 1)); echo "ok   $name"
  else fail=$((fail + 1)); echo "FAIL $name"; sed 's/^/     | /' "$tmp/out.txt"; fi
}
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

# Canned gtest output, in the format GoogleTest prints.
gtest_pass() { # gtest_pass <n>
  printf '[==========] Running %s tests from 2 test suites.\n[----------] Global test environment set-up.\n' "$1"
  printf '[==========] %s tests from 2 test suites ran. (12 ms total)\n[  PASSED  ] %s tests.\n' "$1" "$1"
}
gtest_fail() { # gtest_fail <run> <failed>
  printf '[==========] Running %s tests from 2 test suites.\n' "$1"
  printf '[  FAILED  ] Suite.Broken\n'
  printf '[==========] %s tests from 2 test suites ran. (12 ms total)\n' "$1"
  printf '[  PASSED  ] %s tests.\n' "$(($1 - $2))"
  printf '[  FAILED  ] %s tests, listed below:\n[  FAILED  ] Suite.Broken\n\n %s FAILED TESTS\n' "$2" "$2"
}
gtest_skip() { # gtest_skip <run> <skipped>
  printf '[==========] %s tests from 1 test suite ran. (3 ms total)\n' "$1"
  printf '[  PASSED  ] %s tests.\n[  SKIPPED ] %s test, listed below:\n[  SKIPPED ] Suite.Later\n' "$(($1 - $2))" "$2"
}
put() { # put <dir> <binary> <exit> : writes <binary>.log from stdin and <binary>.exit
  mkdir -p "$1"; cat > "$1/$2.log"; echo "$3" > "$1/$2.exit"
}
build_ok() { mkdir -p "$1"; echo 0 > "$1/build.exit"; }

# --- argument parsing -------------------------------------------------------------
parse_defaults() { nt_parse_args && [ -z "$NT_FILTER" ] && [ -z "$NT_ONLY" ] && [ "$NT_CLEAN" = 0 ]; }
parse_all() {
  nt_parse_args --filter 'WebARKitPoseTest.*' --only webarkit_test --clean &&
    [ "$NT_FILTER" = 'WebARKitPoseTest.*' ] && [ "$NT_ONLY" = webarkit_test ] && [ "$NT_CLEAN" = 1 ]
}
parse_equals() { nt_parse_args --filter=A.B --only=webarkit_param_test && [ "$NT_FILTER" = A.B ] && [ "$NT_ONLY" = webarkit_param_test ]; }
parse_rejects() { nt_parse_args "$@"; [ $? -eq 2 ]; }
selected_all() { nt_parse_args && [ "$(nt_selected_binaries | tr '\n' ' ')" = "webarkit_test webarkit_nft_test webarkit_nft_limit_test webarkit_nft_core_test webarkit_param_test " ]; }
selected_one() { nt_parse_args --only webarkit_nft_test && [ "$(nt_selected_binaries)" = webarkit_nft_test ]; }

t "parse: no option means the full suite"               parse_defaults
t "parse: --filter, --only and --clean"                 parse_all
t "parse: --opt=value form"                             parse_equals
t "parse: unknown option is rejected (2)"               parse_rejects --bogus
t "parse: --only with an unknown binary is rejected (2)" parse_rejects --only webarkit_bogus
t "parse: --filter without a value is rejected (2)"     parse_rejects --filter
t "parse: stray argument is rejected (2)"               parse_rejects WebARKitPoseTest
t "selected: CI order for the full suite"               selected_all
t "selected: --only gives one binary"                   selected_one

# --- summary and exit code --------------------------------------------------------
all_pass() {
  local d="$tmp/all_pass"; build_ok "$d"
  gtest_pass 47 | put "$d" webarkit_test 0;  gtest_pass 16 | put "$d" webarkit_nft_test 0
  gtest_pass 3 | put "$d" webarkit_nft_limit_test 0; gtest_pass 119 | put "$d" webarkit_nft_core_test 0
  gtest_pass 3 | put "$d" webarkit_param_test 0
  out="$(nt_summarize "$d" webarkit_test webarkit_nft_test webarkit_nft_limit_test webarkit_nft_core_test webarkit_param_test)" || return 1
  echo "$out"
  [ "$(echo "$out" | grep -c 'passed')" -eq 5 ] &&
    echo "$out" | grep -Eq '^webarkit_test +47 run, 47 passed, 0 failed$' &&
    echo "$out" | grep -Eq '^webarkit_nft_core_test +119 run, 119 passed, 0 failed$'
}
one_fails() {
  local d="$tmp/one_fails"; build_ok "$d"
  gtest_pass 47 | put "$d" webarkit_test 0; gtest_fail 16 2 | put "$d" webarkit_nft_test 1
  out="$(nt_summarize "$d" webarkit_test webarkit_nft_test webarkit_nft_limit_test)"; rc=$?
  echo "$out"
  [ $rc -eq 1 ] && echo "$out" | grep -Eq '^webarkit_nft_test +16 run, 14 passed, 2 failed +FAILED' &&
    echo "$out" | grep -Eq '^webarkit_nft_limit_test +not run'
}
crashed() {
  local d="$tmp/crashed"; build_ok "$d"
  printf '[==========] Running 3 tests from 1 test suite.\n[ RUN      ] A.B\n' | put "$d" webarkit_param_test 139
  out="$(nt_summarize "$d" webarkit_param_test)"; rc=$?
  echo "$out"; [ $rc -eq 1 ] && echo "$out" | grep -Eq '^webarkit_param_test +crashed or did not finish \(exit 139\)'
}
nonzero_exit_clean_counts() {
  local d="$tmp/nonzero"; build_ok "$d"
  gtest_pass 3 | put "$d" webarkit_param_test 1
  out="$(nt_summarize "$d" webarkit_param_test)"; rc=$?
  echo "$out"; [ $rc -eq 1 ] && echo "$out" | grep -q 'FAILED (exit 1)'
}
build_failed() {
  local d="$tmp/build_failed"; mkdir -p "$d"; echo 2 > "$d/build.exit"
  out="$(nt_summarize "$d" webarkit_test)"; rc=$?
  echo "$out"; [ $rc -eq 1 ] && echo "$out" | grep -Eq '^build +FAILED \(exit 2\)'
}
nothing_ran() {
  local d="$tmp/nothing"; build_ok "$d"
  out="$(nt_summarize "$d" webarkit_test)"; rc=$?
  echo "$out"; [ $rc -eq 1 ]
}
skipped_reported() {
  local d="$tmp/skipped"; build_ok "$d"
  gtest_skip 4 1 | put "$d" webarkit_test 0
  out="$(nt_summarize "$d" webarkit_test)"; rc=$?
  echo "$out"; [ $rc -eq 0 ] && echo "$out" | grep -Eq '^webarkit_test +4 run, 3 passed, 0 failed, 1 skipped$'
}
only_one_ran() {
  local d="$tmp/only"; build_ok "$d"
  gtest_pass 4 | put "$d" webarkit_test 0
  out="$(nt_summarize "$d" webarkit_test)"; rc=$?
  echo "$out"; [ $rc -eq 0 ] && [ "$(echo "$out" | wc -l)" -eq 1 ]
}

no_test_matched() {
  local d="$tmp/zero"; build_ok "$d"
  gtest_pass 0 | put "$d" webarkit_test 0; gtest_pass 0 | put "$d" webarkit_param_test 0
  out="$(nt_summarize "$d" webarkit_test webarkit_param_test)"; rc=$?
  echo "$out"; [ $rc -eq 1 ] && echo "$out" | grep -q 'no test ran'
}
cache_absent() { nt_check_cache "$tmp/none/CMakeCache.txt"; }
cache_ours() {
  mkdir -p "$tmp/c1"; printf 'CMAKE_HOME_DIRECTORY:INTERNAL=/work/tests\n' > "$tmp/c1/CMakeCache.txt"
  nt_check_cache "$tmp/c1/CMakeCache.txt"
}
cache_foreign() {
  mkdir -p "$tmp/c2"; printf 'CMAKE_HOME_DIRECTORY:INTERNAL=/mnt/d/WebARKitLib/tests\n' > "$tmp/c2/CMakeCache.txt"
  out="$(nt_check_cache "$tmp/c2/CMakeCache.txt" 2>&1)"; rc=$?
  echo "$out"; [ $rc -eq 1 ] && echo "$out" | grep -q -- '--clean' && echo "$out" | grep -q '/mnt/d/WebARKitLib/tests'
}

t "summary: a filter that matched no test -> 1"          no_test_matched
t "cache: no tests/build yet is fine"                    cache_absent
t "cache: tests/build configured by this runner is fine" cache_ours
t "cache: tests/build from another environment -> 1, says --clean" cache_foreign
t "summary: all five pass -> 0, one line each with counts" all_pass
t "summary: a failure -> 1, counts, later binaries not run" one_fails
t "summary: a crash without gtest summary -> 1"           crashed
t "summary: non-zero exit with clean counts -> 1"         nonzero_exit_clean_counts
t "summary: build failure -> 1"                           build_failed
t "summary: nothing ran -> 1"                             nothing_ran
t "summary: skipped tests are reported"                   skipped_reported
t "summary: --only prints one line"                       only_one_ran

echo "tests: $((pass + fail)), passed: $pass, failed: $fail"
[ "$fail" -eq 0 ]
