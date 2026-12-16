// Tests for protect-paths.mjs. Run with: node --test .claude/hooks/
// Standard library only. The fixtures are built at test time in a temporary directory.
import { test, before, after } from 'node:test';
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import { mkdtempSync, mkdirSync, writeFileSync, rmSync, realpathSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';
import { decide, normalize } from './protect-paths.mjs';

const SCRIPT = join(dirname(fileURLToPath(import.meta.url)), 'protect-paths.mjs');
const PREFIXES = ['lib/SRC/=AGENTS.md: vendored ARToolKit5 sources', 'include/AR/=AGENTS.md: vendored ARToolKit5 sources'];
const SUPER_PREFIXES = ['emscripten/WebARKitLib/=WebARKitLib AGENTS.md: consumer copy'];

let root; // temporary directory holding every fixture
let repo; // main checkout: .git is a directory
let worktree; // linked worktree: .git is a file
let superRoot; // superproject: .git directory, with a submodule whose .git is a file

before(() => {
  root = realpathSync(mkdtempSync(join(tmpdir(), 'protect-paths-')));
  repo = join(root, 'repo');
  mkdirSync(join(repo, '.git'), { recursive: true });
  worktree = join(root, 'worktree');
  mkdirSync(worktree, { recursive: true });
  writeFileSync(join(worktree, '.git'), 'gitdir: ../repo/.git/worktrees/worktree\n');
  superRoot = join(root, 'super');
  mkdirSync(join(superRoot, '.git'), { recursive: true });
  mkdirSync(join(superRoot, 'emscripten', 'WebARKitLib'), { recursive: true });
  writeFileSync(join(superRoot, 'emscripten', 'WebARKitLib', '.git'), 'gitdir: ../../.git/modules/WebARKitLib\n');
});

after(() => rmSync(root, { recursive: true, force: true }));

// Runs the script as Claude Code does: PreToolUse JSON on stdin, prefixes as arguments.
function run(stdin, prefixes = PREFIXES) {
  const r = spawnSync(process.execPath, [SCRIPT, ...prefixes], { input: stdin, encoding: 'utf8' });
  return { code: r.status, stderr: r.stderr, stdout: r.stdout };
}

function edit(filePath, cwd = root, tool = 'Edit') {
  const key = tool === 'NotebookEdit' ? 'notebook_path' : 'file_path';
  return JSON.stringify({ hook_event_name: 'PreToolUse', cwd, tool_name: tool, tool_input: { [key]: filePath } });
}

const posix = (p) => p.replaceAll('\\', '/');
const backslashed = (p) => p.replaceAll('/', '\\');

test('blocks a protected file given by absolute POSIX-style path', () => {
  const r = run(edit(posix(join(repo, 'lib', 'SRC', 'AR', 'ar.c'))));
  assert.equal(r.code, 2);
  assert.match(r.stderr, /lib\/SRC\/AR\/ar\.c/);
  assert.match(r.stderr, /lib\/SRC\//);
  assert.match(r.stderr, /AGENTS\.md: vendored ARToolKit5 sources/);
  assert.equal(r.stderr.trim().split('\n').length, 1);
});

test('blocks a protected file given by a path with backslashes', () => {
  const r = run(edit(backslashed(join(repo, 'include', 'AR', 'ar.h'))));
  assert.equal(r.code, 2);
  assert.match(r.stderr, /include\/AR\//);
});

test('blocks a protected file given by a path relative to cwd', () => {
  const r = run(edit('lib/SRC/ARUtil/ioapi.c', repo));
  assert.equal(r.code, 2);
});

test('blocks a protected file reached through a worktree (.git file)', () => {
  const r = run(edit(join(worktree, 'lib', 'SRC', 'x.c')));
  assert.equal(r.code, 2);
});

test('blocks a submodule file through the superproject root', () => {
  const file = join(superRoot, 'emscripten', 'WebARKitLib', 'WebARKit', 'WebARKitPattern.cpp');
  const r = run(edit(file), SUPER_PREFIXES);
  assert.equal(r.code, 2);
  assert.match(r.stderr, /emscripten\/WebARKitLib\//);
});

test('blocks when the prefix matches relative to the nested submodule root', () => {
  const r = run(edit(join(superRoot, 'emscripten', 'WebARKitLib', 'lib', 'SRC', 'x.c')));
  assert.equal(r.code, 2);
});

test('allows a near-miss prefix (lib/SRCX/)', () => {
  const r = run(edit(join(repo, 'lib', 'SRCX', 'x.c')));
  assert.equal(r.code, 0);
  assert.equal(r.stderr, '');
});

test('allows a normal file, silently', () => {
  const r = run(edit(join(repo, 'WebARKit', 'WebARKitPattern.cpp')));
  assert.equal(r.code, 0);
  assert.equal(r.stderr, '');
  assert.equal(r.stdout, '');
});

test('allows a protected-looking path outside any repository', () => {
  const r = run(edit(join(root, 'lib', 'SRC', 'x.c')));
  assert.equal(r.code, 0);
});

test('blocks a NotebookEdit on a protected path (notebook_path)', () => {
  const r = run(edit(join(repo, 'lib', 'SRC', 'nb.ipynb'), root, 'NotebookEdit'));
  assert.equal(r.code, 2);
});

test('blocks Write and MultiEdit on a protected path', () => {
  assert.equal(run(edit(join(repo, 'lib', 'SRC', 'x.c'), root, 'Write')).code, 2);
  assert.equal(run(edit(join(repo, 'lib', 'SRC', 'x.c'), root, 'MultiEdit')).code, 2);
});

test('ignores tools that do not write (Read)', () => {
  const r = run(edit(join(repo, 'lib', 'SRC', 'x.c'), root, 'Read'));
  assert.equal(r.code, 0);
});

test('allows input without a path', () => {
  const r = run(JSON.stringify({ hook_event_name: 'PreToolUse', cwd: root, tool_name: 'Edit', tool_input: {} }));
  assert.equal(r.code, 0);
});

test('malformed JSON: allows the call and writes a warning (non-blocking exit 1)', () => {
  const r = run('{not json');
  assert.equal(r.code, 1);
  assert.match(r.stderr, /protect-paths: warning/);
});

// Windows path spellings, decided with an injected platform and .git lookup, so they run
// on any host. The repository root is D:/repo or //server/share/repo.
const winInput = (p) => ({ cwd: 'D:/', tool_name: 'Edit', tool_input: { file_path: p } });
const gitAt = (...roots) => (dir) => roots.includes(dir);

test('Windows: UNC paths are matched, not silently allowed', () => {
  const r = decide(winInput('\\\\server\\share\\repo\\lib\\SRC\\x.c'), PREFIXES, { platform: 'win32', hasGit: gitAt('//server/share/repo') });
  assert.equal(r.block, true);
});

test('Windows: \\\\?\\ long paths are matched, drive and UNC forms', () => {
  const opts = { platform: 'win32', hasGit: gitAt('D:/repo', '//server/share/repo') };
  assert.equal(decide(winInput('\\\\?\\D:\\repo\\lib\\SRC\\x.c'), PREFIXES, opts).block, true);
  assert.equal(decide(winInput('\\\\?\\UNC\\server\\share\\repo\\lib\\SRC\\x.c'), PREFIXES, opts).block, true);
});

test('Windows: trailing dots and spaces in a segment do not bypass the guard', () => {
  const opts = { platform: 'win32', hasGit: gitAt('D:/repo') };
  assert.equal(decide(winInput('D:\\repo\\lib\\SRC.\\x.c'), PREFIXES, opts).block, true);
  assert.equal(decide(winInput('D:\\repo\\lib\\SRC \\x.c'), PREFIXES, opts).block, true);
});

test('Linux: a trailing dot is part of the name (lib/SRC./ is another directory)', () => {
  const r = decide({ cwd: '/', tool_name: 'Edit', tool_input: { file_path: '/repo/lib/SRC./x.c' } }, PREFIXES, { platform: 'linux', hasGit: gitAt('/repo') });
  assert.equal(r.block, false);
});

test('Git Bash /c/... paths become C:/... on Windows only', () => {
  assert.equal(normalize('/c/x/y', undefined, 'win32'), 'C:/x/y');
  assert.equal(normalize('/c/x/y', undefined, 'linux'), '/c/x/y');
});

test('case folding happens on Windows only (injected platform)', () => {
  const file = posix(join(repo, 'LIB', 'src', 'x.c'));
  const input = { cwd: root, tool_name: 'Edit', tool_input: { file_path: file } };
  assert.equal(decide(input, PREFIXES, { platform: 'win32' }).block, true);
  assert.equal(decide(input, PREFIXES, { platform: 'linux' }).block, false);
});
