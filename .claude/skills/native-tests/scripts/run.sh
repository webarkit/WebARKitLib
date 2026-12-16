#!/usr/bin/env bash
# /native-tests: build and run WebARKitLib's native test suite as CI does, in Docker
# ubuntu:24.04, from Git Bash on Windows or from Linux.
# Usage: bash run.sh [--filter <gtest filter>] [--only <binary>] [--clean]
# The checkout or worktree that contains the current directory is mounted at /work.
set -u
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib.sh
. "$here/lib.sh"

nt_parse_args "$@"
case $? in 0) ;; 3) exit 0 ;; *) exit 2 ;; esac

command -v docker > /dev/null 2>&1 || { echo "native-tests: docker is not on PATH" >&2; exit 2; }
root="$(git rev-parse --show-toplevel 2> /dev/null)"
if [ -z "$root" ] || [ ! -f "$root/tests/CMakeLists.txt" ] || [ ! -f "$root/tests/pinball.jpg" ]; then
  echo "native-tests: run it from inside a WebARKitLib checkout or worktree" >&2
  exit 2
fi

if [ "$NT_CLEAN" = 0 ]; then nt_check_cache "$root/tests/build/CMakeCache.txt" || exit 2; fi

# Docker on Windows needs Windows paths (C:/...), not Git Bash ones (/c/...).
host_path() { if command -v cygpath > /dev/null 2>&1; then cygpath -m "$1"; else printf '%s\n' "$1"; fi; }

logs="$(mktemp -d "${TMPDIR:-/tmp}/webarkitlib-native-tests.XXXXXX")"
logs_host="$(host_path "$logs")"
root_host="$(host_path "$root")"
here_host="$(host_path "$here")"

# The packages are installed once, into a local image. The image carries a hash of the
# Dockerfile, and is rebuilt when the Dockerfile changes.
image="webarkitlib-native-tests:ubuntu-24.04"
want="$(sha256sum "$here/Dockerfile" | cut -c1-16)"
have="$(docker image inspect -f '{{index .Config.Labels "webarkitlib.dockerfile"}}' "$image" 2> /dev/null || true)"
if [ "$have" = "$want" ]; then
  echo "image:  $image (reused)"
else
  echo "image:  building $image"
  if ! docker build -t "$image" --label "webarkitlib.dockerfile=$want" - < "$here/Dockerfile" > "$logs/image.log" 2>&1; then
    echo "native-tests: image build failed, see $logs_host/image.log" >&2
    exit 1
  fi
fi

user=()
case "$(uname -s)" in
  MINGW* | MSYS* | CYGWIN*) ;;                  # Docker Desktop maps ownership itself
  *) user=(--user "$(id -u):$(id -g)") ;;       # keep tests/build owned by the caller
esac

echo "source: $root_host"
echo "logs:   $logs_host"
[ -d "$root/tests/build" ] && [ "$NT_CLEAN" = 0 ] || echo "build:  fresh tests/build: GoogleTest and OpenCV are built first, which takes a while"

# Git Bash rewrites arguments that look like POSIX paths, so -w /work would reach Docker as
# C:/Program Files/Git/work. MSYS_NO_PATHCONV=1 turns that off for this command; the host
# paths above are already in Windows form. On Linux the variable has no effect.
# --init forwards Ctrl-C to the build (bash as PID 1 in the container would ignore it).
MSYS_NO_PATHCONV=1 docker run --rm --init "${user[@]}" \
  -v "$root_host:/work" -v "$here_host:/native-tests:ro" -v "$logs_host:/logs" -w /work \
  -e NT_RUN="$(nt_selected_binaries | tr '\n' ' ')" -e NT_FILTER="$NT_FILTER" -e NT_CLEAN="$NT_CLEAN" \
  "$image" bash /native-tests/in-container.sh > "$logs/container.log" 2>&1
docker_rc=$?
if [ "$docker_rc" != 0 ]; then
  echo "native-tests: docker run failed (exit $docker_rc; 137 usually means Docker ran out of memory)." >&2
  echo "native-tests: see container.log, configure.log and build.log in $logs_host" >&2
  exit 1
fi

echo
nt_summarize "$logs" $(nt_selected_binaries)
rc=$?
echo
echo "logs:   $logs_host"
[ "$rc" = 0 ] && echo "result: PASSED" || echo "result: FAILED: read the binary's log above before drawing a conclusion"
exit "$rc"
