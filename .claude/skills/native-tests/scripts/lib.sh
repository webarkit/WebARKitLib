# Functions shared by run.sh and its tests (lib.test.sh). Sourced, not executed.

# The five test binaries, in the order .github/workflows/test.yml runs them.
NT_BINARIES="webarkit_test webarkit_nft_test webarkit_nft_limit_test webarkit_nft_core_test webarkit_param_test"

nt_usage() {
  cat <<'EOF'
Usage: run.sh [--filter <gtest filter>] [--only <binary>] [--clean]
  --filter <f>  pass --gtest_filter=<f> to every binary that runs
  --only <b>    run one binary: webarkit_test, webarkit_nft_test, webarkit_nft_limit_test,
                webarkit_nft_core_test or webarkit_param_test
  --clean       delete tests/build first (OpenCV and GoogleTest are then rebuilt)
With no option: the full suite, as CI runs it.
EOF
}

# Sets NT_FILTER, NT_ONLY and NT_CLEAN. Returns 2 on a usage error, 3 for --help.
nt_parse_args() {
  NT_FILTER=""; NT_ONLY=""; NT_CLEAN=0
  while [ $# -gt 0 ]; do
    case "$1" in
      --filter=*) NT_FILTER="${1#--filter=}" ;;
      --only=*) NT_ONLY="${1#--only=}" ;;
      --filter|--only)
        if [ $# -lt 2 ] || [ -z "$2" ]; then echo "native-tests: $1 needs a value" >&2; nt_usage >&2; return 2; fi
        if [ "$1" = --filter ]; then NT_FILTER="$2"; else NT_ONLY="$2"; fi
        shift ;;
      --clean) NT_CLEAN=1 ;;
      -h|--help) nt_usage; return 3 ;;
      *) echo "native-tests: unknown argument: $1" >&2; nt_usage >&2; return 2 ;;
    esac
    shift
  done
  if [ -n "$NT_ONLY" ]; then
    case " $NT_BINARIES " in
      *" $NT_ONLY "*) ;;
      *) echo "native-tests: unknown binary: $NT_ONLY" >&2; nt_usage >&2; return 2 ;;
    esac
  fi
  return 0
}

# The binaries to run, one per line, in CI order.
nt_selected_binaries() {
  if [ -n "$NT_ONLY" ]; then echo "$NT_ONLY"; else printf '%s\n' $NT_BINARIES; fi
}

# nt_summarize <log dir> <binary...>
# Reads build.exit and, per binary, <binary>.log and <binary>.exit as the container wrote
# them. Prints one line per binary; returns 0 only if the build passed, at least one binary
# ran, and every binary that ran passed.
nt_summarize() {
  local dir="$1"; shift
  local build_rc
  build_rc="$(cat "$dir/build.exit" 2>/dev/null || echo missing)"
  if [ "$build_rc" != 0 ]; then
    printf '%-24s FAILED (exit %s): see configure.log and build.log\n' build "$build_rc"
    return 1
  fi
  local rc=0 ran=0 stopped=0 tests=0 b log code total passed failed skipped line
  for b in "$@"; do
    if [ ! -f "$dir/$b.exit" ]; then
      if [ "$stopped" = 1 ]; then
        printf '%-24s not run (stopped at the first failure, as CI does)\n' "$b"
      else
        printf '%-24s not run\n' "$b"; rc=1
      fi
      continue
    fi
    ran=$((ran + 1))
    log="$dir/$b.log"
    code="$(cat "$dir/$b.exit")"
    total="$(sed -nE 's/^\[==========\] ([0-9]+) tests? from .* ran\..*/\1/p' "$log" | tail -n 1)"
    if [ -z "$total" ]; then
      printf '%-24s crashed or did not finish (exit %s): no gtest summary\n' "$b" "$code"
      rc=1; stopped=1; continue
    fi
    tests=$((tests + total))
    passed="$(sed -nE 's/^\[  PASSED  \] ([0-9]+) tests?\..*/\1/p' "$log" | tail -n 1)"
    failed="$(sed -nE 's/^\[  FAILED  \] ([0-9]+) tests?, listed below:.*/\1/p' "$log" | tail -n 1)"
    skipped="$(sed -nE 's/^\[  SKIPPED \] ([0-9]+) tests?, listed below:.*/\1/p' "$log" | tail -n 1)"
    line="$(printf '%-24s %s run, %s passed, %s failed' "$b" "$total" "${passed:-0}" "${failed:-0}")"
    [ -n "$skipped" ] && line="$line, $skipped skipped"
    if [ "$code" != 0 ] || [ "${failed:-0}" != 0 ]; then
      line="$line  FAILED (exit $code)"; rc=1; stopped=1
    fi
    echo "$line"
  done
  [ "$ran" -gt 0 ] || rc=1
  if [ "$ran" -gt 0 ] && [ "$tests" = 0 ]; then
    echo "no test ran: check the --filter pattern"; rc=1
  fi
  return "$rc"
}

# nt_check_cache <tests/build/CMakeCache.txt>
# The container sees the sources at /work/tests. A tests/build configured elsewhere (WSL,
# a native Linux build) makes CMake refuse to configure, so say so and how to fix it.
nt_check_cache() {
  [ -f "$1" ] || return 0
  local home
  home="$(sed -nE 's/^CMAKE_HOME_DIRECTORY:INTERNAL=(.*)$/\1/p' "$1" | tr -d '\r')"
  if [ -n "$home" ] && [ "$home" != /work/tests ]; then
    echo "native-tests: tests/build was configured for $home, not by this runner (/work/tests)." >&2
    echo "native-tests: rerun with --clean to rebuild it here (the other environment must then rebuild too)." >&2
    return 1
  fi
  return 0
}
