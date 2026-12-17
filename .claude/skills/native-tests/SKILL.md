---
name: native-tests
description: Use when WebARKitLib's native GoogleTest suite has to run - before saying a C++ change is done, before opening a PR, when a test fails in CI, or to run one binary or gtest filter while iterating. Builds and runs tests/build in Docker ubuntu:24.04 exactly as .github/workflows/test.yml does, from Git Bash on Windows or from Linux.
argument-hint: "[--filter <gtest filter>] [--only <binary>] [--clean]"
---

# native-tests

Runs WebARKitLib's native test suite the way CI does: Docker `ubuntu:24.04` with CI's
packages, `cmake -DEMSCRIPTEN_COMP=0` in `tests/build`, then `webarkit_test`,
`webarkit_nft_test`, `webarkit_nft_limit_test`, `webarkit_nft_core_test` and
`webarkit_param_test`, stopping at the first binary that fails, as CI does.
Use this command instead of a hand-made cmake, WSL or Docker command line: those
drift from CI.

## Run

From inside the WebARKitLib checkout or worktree to test (it is mounted at `/work`):

```bash
bash "${CLAUDE_SKILL_DIR}/scripts/run.sh" $ARGUMENTS
```

| Option | Effect |
|---|---|
| (none) | the full suite, as CI runs it |
| `--only <binary>` | run one of the five binaries |
| `--filter <gtest filter>` | pass `--gtest_filter=<filter>` to every binary that runs |
| `--clean` | delete `tests/build` first (GoogleTest and OpenCV are rebuilt) |

The first run in a checkout builds OpenCV and takes a long while; later runs reuse
`tests/build`. The Docker image (`webarkitlib-native-tests:ubuntu-24.04`) is built once and
reused until `scripts/Dockerfile` changes. `webarkit_nft_core_test` alone takes about
3 minutes: while iterating, use `--only` and `--filter`, and run the full suite before a
commit or PR. Run the command in the background if your harness limits command time.

## Read the result

```
webarkit_test            47 run, 47 passed, 0 failed
webarkit_nft_test        16 run, 14 passed, 2 failed  FAILED (exit 1)
webarkit_nft_limit_test  not run (stopped at the first failure, as CI does)
...
logs:   <temporary directory>
result: FAILED: read the binary's log above before drawing a conclusion
```

- Exit code 0 and `result: PASSED` only when the build passed, every binary that ran
  passed, and at least one test ran (`no test ran` means the `--filter` matched nothing).
- The log directory holds `configure.log`, `build.log`, `<binary>.log` (the full gtest
  output) and `container.log`. It is kept after the run; delete it when done.
- A `build FAILED` line means the binaries did not run: read `configure.log`, then `build.log`.
- `tests/build was configured for <dir>`: a WSL or native build owns `tests/build`.
  Rerun with `--clean`; the other environment then needs its own clean build.

## On a failure

1. Open `<logs>/<binary>.log` and read the failing test's assertion and `file:line`.
   The summary line says *that* a binary failed, never *why*.
2. Only then say what failed and why, quoting the assertion. Do not call a failure
   flaky or unrelated without evidence from the log, such as the same failure on `dev`.
3. Re-run just that test with `--only <binary> --filter 'Suite.Test'` while fixing,
   then the full suite before claiming the change is done.

## Notes

- On Windows the script sets `MSYS_NO_PATHCONV=1` around `docker run` (Git Bash would
  otherwise rewrite `/work`) and hands Docker Windows-form paths.
- `tests/build` must sit directly inside `tests/`: `webarkit_test` opens `../pinball.jpg`.
- The runner's own tests: `bash "${CLAUDE_SKILL_DIR}/scripts/lib.test.sh"` (no Docker). The guard's: `node --test .claude/hooks/protect-paths.test.mjs`.
