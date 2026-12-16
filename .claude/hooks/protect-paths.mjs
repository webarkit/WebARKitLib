#!/usr/bin/env node
// PreToolUse guard: refuses Edit, Write, MultiEdit and NotebookEdit calls on protected paths.
// Node standard library only; works on Windows (native paths, Git Bash) and Linux.
//
// Usage (from .claude/settings.json):
//   node protect-paths.mjs '<prefix>=<rule source>' ...
// e.g. 'lib/SRC/=AGENTS.md: vendored ARToolKit5 sources'. A prefix is repository-relative
// and matches whole path segments: lib/SRC/ matches lib/SRC/x.c, not lib/SRCX/x.c.
// Matching ignores case on Windows only.
//
// The file is matched against every repository that contains it: each ancestor directory
// with a .git entry (a directory in a main checkout, a file in a worktree or submodule).
// So a prefix works from a worktree, and a superproject prefix such as
// emscripten/WebARKitLib/ still matches inside the submodule, which has its own .git.
//
// Exit codes, as https://code.claude.com/docs/en/hooks documents them for PreToolUse:
//   0  allow, silently;
//   2  block; the one line on stderr is the reason shown to Claude;
//   1  non-blocking error: the call proceeds and the user sees the warning. Used when the
//      input cannot be read, so that a broken guard does not stop all work.
//
// Known limit: the guard only sees the file tools. An edit made through Bash (sed -i,
// a redirection, a script) is not checked.
import { existsSync, readFileSync, realpathSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

// Tools that write a file, and the tool_input field that names it. MultiEdit is not in the
// current documentation; it is kept for older Claude Code versions and reads file_path.
const PATH_FIELD = { Edit: 'file_path', Write: 'file_path', MultiEdit: 'file_path', NotebookEdit: 'notebook_path' };

// Turns any path spelling into forward slashes, resolved against cwd when relative.
// A backslash is always taken as a separator, also on Linux.
export function normalize(p, cwd, platform = process.platform) {
  let s = String(p).replaceAll('\\', '/');
  if (platform === 'win32') {
    const m = /^\/([A-Za-z])(\/|$)/.exec(s); // Git Bash style /c/... -> C:/...
    if (m) s = `${m[1].toUpperCase()}:/${s.slice(m[0].length)}`;
  }
  const isAbs = s.startsWith('/') || /^[A-Za-z]:\//.test(s);
  if (!isAbs && cwd) s = `${normalize(cwd, undefined, platform).replace(/\/+$/, '')}/${s}`;
  const out = [];
  for (const seg of s.split('/')) {
    if (seg === '.' || (seg === '' && out.length > 0)) continue;
    if (seg === '..') { if (out.length > 1) out.pop(); continue; }
    out.push(seg);
  }
  return out.join('/');
}

// Parses '<prefix>=<rule source>' arguments.
export function parsePrefixes(args) {
  return args.map((a) => {
    const i = a.indexOf('=');
    const prefix = (i < 0 ? a : a.slice(0, i)).replaceAll('\\', '/');
    const segs = prefix.split('/').filter((s) => s !== '' && s !== '.');
    return { prefix: `${segs.join('/')}/`, segs, source: i < 0 ? 'protected path' : a.slice(i + 1) };
  }).filter((p) => p.segs.length > 0);
}

// Every ancestor directory of the file that holds a .git entry, innermost first,
// with the file's path segments below it.
function repositoryRoots(file, hasGit) {
  const segs = file.split('/');
  const roots = [];
  for (let i = segs.length - 1; i >= 1; i--) {
    let dir = segs.slice(0, i).join('/');
    if (dir === '') dir = '/';
    else if (/^[A-Za-z]:$/.test(dir)) dir += '/';
    if (hasGit(dir)) roots.push({ dir, rest: segs.slice(i) });
  }
  return roots;
}

const gitEntryExists = (dir) => existsSync(`${dir.replace(/\/$/, '')}/.git`);

// Decides one PreToolUse input. Returns { block, message }.
export function decide(input, prefixArgs, { platform = process.platform, hasGit = gitEntryExists } = {}) {
  const field = PATH_FIELD[input?.tool_name];
  const raw = field && input?.tool_input?.[field];
  if (!raw) return { block: false };
  const file = normalize(raw, input.cwd, platform);
  const fold = platform === 'win32' ? (s) => s.toLowerCase() : (s) => s;
  const prefixes = parsePrefixes(prefixArgs);
  for (const { dir, rest } of repositoryRoots(file, hasGit)) {
    for (const p of prefixes) {
      if (p.segs.length < rest.length && p.segs.every((s, k) => fold(s) === fold(rest[k]))) {
        return {
          block: true,
          message: `protect-paths: refused to edit ${rest.join('/')} (in ${dir}): ${p.prefix} is protected (${p.source}).`,
        };
      }
    }
  }
  return { block: false };
}

function main() {
  let input;
  try {
    input = JSON.parse(readFileSync(0, 'utf8'));
  } catch (e) {
    process.stderr.write(`protect-paths: warning: cannot read the hook input (${e.message}); allowing the call.\n`);
    process.exit(1);
  }
  const { block, message } = decide(input, process.argv.slice(2));
  if (block) {
    process.stderr.write(`${message}\n`);
    process.exit(2);
  }
  process.exit(0);
}

// Run main() only when executed as a script, not when the tests import this module.
function invokedDirectly() {
  try {
    const self = fileURLToPath(import.meta.url);
    const invoked = realpathSync(process.argv[1] ?? '');
    return process.platform === 'win32' ? self.toLowerCase() === invoked.toLowerCase() : self === invoked;
  } catch {
    return false;
  }
}
if (invokedDirectly()) main();
