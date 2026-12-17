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
// It also means that a prefix applies inside any repository nested in the project, such
// as a clone or a worktree under .claude/worktrees/.
//
// Links: the check runs on the path as given (lexical) and again on its real path, with
// symlinks and junctions resolved (fs.realpathSync.native; for a new file, on its nearest
// existing ancestor). The call is refused if either matches, so a link into lib/SRC/ is
// refused, and a path refused today is never allowed through a link. If the real path
// cannot be resolved (permissions, a link loop), the lexical check alone decides.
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

// Tools that write a file, and the tool_input field that names it. MultiEdit is not in the
// current documentation; it is kept for older Claude Code versions and reads file_path.
const PATH_FIELD = { Edit: 'file_path', Write: 'file_path', MultiEdit: 'file_path', NotebookEdit: 'notebook_path' };

// Turns any path spelling into forward slashes, resolved against cwd when relative.
// A backslash is always taken as a separator, also on Linux. On Windows it also accepts
// Git Bash paths (/c/...), \\?\ long paths and UNC paths (kept as //server/share/...),
// and drops the trailing dots and spaces that Windows ignores in a path segment.
export function normalize(p, cwd, platform = process.platform) {
  const win = platform === 'win32';
  let s = String(p).replaceAll('\\', '/');
  if (win) {
    if (/^\/\/[?.]\/UNC\//i.test(s)) s = `//${s.slice(8)}`; // //?/UNC/server/share/... -> //server/share/...
    else if (/^\/\/[?.]\//.test(s)) s = s.slice(4); // //?/D:/... -> D:/...
    const m = /^\/([A-Za-z])(\/|$)/.exec(s); // Git Bash style /c/... -> C:/...
    if (m) s = `${m[1].toUpperCase()}:/${s.slice(m[0].length)}`;
  }
  const unc = win && /^\/\/[^/]/.test(s);
  const isAbs = s.startsWith('/') || /^[A-Za-z]:\//.test(s);
  if (!isAbs && cwd) return normalize(`${normalize(cwd, undefined, platform).replace(/\/+$/, '')}/${s}`, undefined, platform);
  const out = [];
  const keep = unc ? 2 : 1; // segments '..' cannot remove: the root, or server and share
  for (let seg of (unc ? s.slice(2) : s).split('/')) {
    if (win && seg !== '.' && seg !== '..') seg = seg.replace(/[. ]+$/, '');
    if (seg === '.' || (seg === '' && out.length > 0)) continue;
    if (seg === '..') { if (out.length > keep) out.pop(); continue; }
    out.push(seg);
  }
  return (unc ? '//' : '') + out.join('/');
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
  const shallowest = file.startsWith('//') ? 4 : 1; // a UNC path's root is //server/share
  for (let i = segs.length - 1; i >= shallowest; i--) {
    let dir = segs.slice(0, i).join('/');
    if (dir === '') dir = '/';
    else if (/^[A-Za-z]:$/.test(dir)) dir += '/';
    if (hasGit(dir)) roots.push({ dir, rest: segs.slice(i) });
  }
  return roots;
}

const gitEntryExists = (dir) => existsSync(`${dir.replace(/\/$/, '')}/.git`);

// The real path of a normalized path: the file's own if it exists, otherwise its nearest
// existing ancestor's with the missing segments appended (a new file). Returns null when
// realpath fails for another reason (permissions, a link loop): the caller then relies on
// the lexical path alone.
export function realPath(file, realpath, platform = process.platform) {
  const segs = file.split('/');
  const shallowest = file.startsWith('//') ? 4 : 1;
  for (let i = segs.length; i >= shallowest; i--) {
    let dir = segs.slice(0, i).join('/');
    if (dir === '') dir = '/';
    else if (/^[A-Za-z]:$/.test(dir)) dir += '/';
    try {
      const real = normalize(realpath(dir), undefined, platform);
      return [real.replace(/\/$/, ''), ...segs.slice(i)].join('/');
    } catch (e) {
      if (e?.code !== 'ENOENT' && e?.code !== 'ENOTDIR') return null;
    }
  }
  return null;
}

// Decides one PreToolUse input. Returns { block, message }.
// Both the lexical path and the real path are checked: a link into a protected directory
// is refused, and nothing the lexical check refuses can become allowed through a link.
export function decide(input, prefixArgs, { platform = process.platform, hasGit = gitEntryExists, realpath = realpathSync.native } = {}) {
  const field = PATH_FIELD[input?.tool_name];
  const raw = field && input?.tool_input?.[field];
  if (!raw) return { block: false };
  const file = normalize(raw, input.cwd, platform);
  const fold = platform === 'win32' ? (s) => s.toLowerCase() : (s) => s;
  const prefixes = parsePrefixes(prefixArgs);
  const check = (path, via) => {
    for (const { dir, rest } of repositoryRoots(path, hasGit)) {
      for (const p of prefixes) {
        if (p.segs.length < rest.length && p.segs.every((s, k) => fold(s) === fold(rest[k]))) {
          return {
            block: true,
            message: `protect-paths: refused to edit ${rest.join('/')} (in ${dir})${via}: ${p.prefix} is protected (${p.source}).`,
          };
        }
      }
    }
    return null;
  };
  const lexical = check(file, '');
  if (lexical) return lexical;
  const real = realPath(file, realpath, platform);
  if (real && fold(real) !== fold(file)) return check(real, `, reached through a link as ${file}`) ?? { block: false };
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

// Run main() when node runs this file, not when the tests import it. Only the file name is
// compared, so running the script itself through a symlink, junction or subst drive cannot
// turn the guard off silently.
if (/(^|[\\/])protect-paths\.mjs$/i.test(process.argv[1] ?? '')) main();
