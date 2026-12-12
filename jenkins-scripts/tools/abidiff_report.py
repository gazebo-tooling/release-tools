#!/usr/bin/env python3
"""
Turn the libabigail output of the ABI checker job into a verdict and an HTML
report that says where each change is.

The job leaves a work dir with:
  base.headers, pr.headers   headers installed by each side, relative paths
  <lib>.so/base.abi, pr.abi  abidw dumps (missing when that side has no lib)
  <lib>.so/abidw.failed      present when abidw failed on either side
  <lib>.so/abidiff.txt, abidiff.rc
                             abidiff --leaf-changes-only --impacted-interfaces
                             output and exit code

It writes <out-dir>/compat_report.html and <out-dir>/verdict (one word:
compatible, incompatible or error) and exits 0; the job turns the verdict
into the build result.
"""

from __future__ import annotations

import argparse
import html
import os
import re
import sys
import traceback
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

COUNT_KEYS = ('functions_removed', 'functions_changed', 'functions_added',
              'variables_removed', 'variables_changed', 'variables_added',
              'types_changed')

_FILTERED = r'(?: \(\d+ filtered out\))?'
# '(N filtered out)' goes after the Removed and Changed counts, after the
# word 'function'/'variable', and between the count and 'leaf type'
_SUMMARY = re.compile(
    rf'^Removed/Changed/Added (functions|variables) summary: (\d+) Removed{_FILTERED}, '
    rf'(\d+) Changed{_FILTERED}, (\d+) Added (?:function|variable)s?{_FILTERED}$')
_SUMMARY_TYPES = re.compile(rf'^Changed leaf types summary: (\d+){_FILTERED} leaf types? changed$')
_SUMMARY_LEAF = re.compile(r'^Leaf changes summary: ')
_SECTION = re.compile(r'^\d+ (Removed|Added|Changed) (function|variable)s?:$')
_SECTION_SUBTYPE = re.compile(r'^\d+ (function|variable)s? with some sub-type change:$')
_TYPE_START = re.compile(r"^'(.*) at ([^:']+):(\d+):\d+' changed:$")
_REMOVED_ADDED = re.compile(r"^  \[([DA])\] '(.*)'(?:\s+\{([^,}]+)(?:, aliases [^}]*)?\})?$")
_CHANGED_FUNCTION = re.compile(r"^  \[C\] '(.*)'(?: at ([^:]+):(\d+):\d+)? has some sub-type changes:$")
_CHANGED_VARIABLE = re.compile(r"^  \[C\] '(.*)' was changed to '(.*)'(?: at ([^:]+):(\d+):\d+)?:$")
_IMPACTED = re.compile(r'^  (?:one|\d+) impacted interfaces?:$')

_HEADER_SUFFIXES = ('.h', '.hh', '.hpp', '.hxx')
_SCOPE_TAGS = ('namespace-decl', 'class-decl', 'union-decl')
_CLASS_TAGS = ('class-decl', 'union-decl')
_INDEXED_TAGS = ('function-decl', 'var-decl', 'class-decl', 'union-decl',
                 'enum-decl', 'typedef-decl')


@dataclass
class Entry:
    kind: str                       # 'function' | 'variable' | 'type'
    change: str                     # 'removed' | 'added' | 'changed'
    name: str                       # declaration as abidiff prints it
    symbol: str | None              # mangled name, removed/added entries
    loc: tuple[str, int] | None     # (basename, line) printed by abidiff
    details: list[str] = field(default_factory=list)
    impacted: list[str] = field(default_factory=list)


@dataclass
class LeafReport:
    entries: list[Entry]
    counts: dict[str, int]
    understood: bool


@dataclass
class Decl:
    qname: str
    filepath: str | None
    line: int | None
    scope_filepath: str | None      # enclosing class-decl/union-decl file


@dataclass
class LibResult:
    name: str
    verdict: str                    # 'compatible' | 'incompatible' | 'error'
    note: str
    counted: list[tuple[Entry, Decl | None]]
    private: list[tuple[Entry, Decl | None]]
    raw: str


@dataclass
class ReportContext:
    lib_name: str
    dest_branch: str
    src_branch: str
    base_repo: str
    base_commit: str
    src_repo: str
    src_commit: str
    source_prefixes: list[str]  # where the job may build from: /tmp/<lib>, the workspace


def _loc(file, line):
    return (file, int(line)) if file else None


def parse_leaf_report(text: str) -> LeafReport:
    """Parse abidiff --leaf-changes-only --impacted-interfaces output.

    understood is False for any top-level line not known here, for entries
    that do not add up to the summary lines, and for text without summary.
    """
    counts = dict.fromkeys(COUNT_KEYS, 0)
    entries = []
    understood = True
    seen_summary = False
    section = None          # (kind, change) of the current list
    current = None          # entry the indented lines belong to
    indent = 0              # indentation of the current entry's details
    in_impacted = False
    for line in text.splitlines():
        if not line.strip():
            continue
        if not line.startswith(' '):
            current, in_impacted = None, False
            if m := _SUMMARY.match(line):
                kind = m.group(1)
                for change, value in zip(('removed', 'changed', 'added'), m.groups()[1:]):
                    counts[f'{kind}_{change}'] = int(value)
                seen_summary = True
            elif m := _SUMMARY_TYPES.match(line):
                counts['types_changed'] = int(m.group(1))
                seen_summary = True
            elif _SUMMARY_LEAF.match(line):
                seen_summary = True
            elif m := _SECTION.match(line):
                section = (m.group(2), m.group(1).lower())
            elif m := _SECTION_SUBTYPE.match(line):
                section = (m.group(1), 'changed')
            elif m := _TYPE_START.match(line):
                section = None
                current = Entry('type', 'changed', m.group(1), None, _loc(m.group(2), m.group(3)))
                entries.append(current)
                indent = 2
            else:
                understood = False
            continue
        if section and (m := _REMOVED_ADDED.match(line)):
            change = 'removed' if m.group(1) == 'D' else 'added'
            current = Entry(section[0], change, m.group(2), m.group(3), None)
        elif section and (m := _CHANGED_VARIABLE.match(line)):
            current = Entry(section[0], 'changed', m.group(2), None, _loc(m.group(3), m.group(4)))
        elif section and (m := _CHANGED_FUNCTION.match(line)):
            current = Entry(section[0], 'changed', m.group(1), None, _loc(m.group(2), m.group(3)))
        elif current and current.kind == 'type' and _IMPACTED.match(line):
            in_impacted = True
            continue
        elif current and in_impacted and line.startswith('    '):
            current.impacted.append(line.strip())
            continue
        elif current:
            current.details.append(line[indent:])
            continue
        else:
            understood = False
            continue
        entries.append(current)
        indent = 4
    if text.strip() and not seen_summary:
        understood = False
    parsed = dict.fromkeys(COUNT_KEYS, 0)
    for entry in entries:
        key = 'types_changed' if entry.kind == 'type' else f'{entry.kind}s_{entry.change}'
        parsed[key] += 1
    if parsed != counts:
        understood = False
    return LeafReport(entries, counts, understood)


class AbiIndex:
    """Locations of the declarations in an abidw (ABIXML) dump."""

    def __init__(self, path: Path):
        self.by_symbol: dict[str, Decl] = {}
        self.by_location: dict[tuple[str, int], list[Decl]] = {}
        self.elf_functions = 0      # exported function symbols
        self.debug_functions = 0    # function-decls tied to one of them
        in_elf_functions = False
        names = []      # names of the enclosing namespaces/classes
        classes = []    # files of the enclosing classes
        stack = []      # per open element: (pushed a name, pushed a class)
        # A gz-sim dump is tens of MB: stream it, never build the whole tree
        for event, elem in ET.iterparse(path, events=('start', 'end')):
            if elem.tag == 'elf-function-symbols':
                in_elf_functions = event == 'start'
            if event == 'end':
                pushed_name, pushed_class = stack.pop()
                if pushed_name:
                    names.pop()
                if pushed_class:
                    classes.pop()
                elem.clear()
                continue
            if in_elf_functions and elem.tag == 'elf-symbol':
                self.elf_functions += 1
            if elem.tag == 'function-decl' and elem.get('elf-symbol-id'):
                self.debug_functions += 1
            name, filepath, line = elem.get('name'), elem.get('filepath'), elem.get('line')
            if elem.tag in _INDEXED_TAGS and name and filepath and line:
                decl = Decl('::'.join(names + [name]), filepath, int(line),
                            classes[-1] if classes else None)
                key = (os.path.basename(filepath), int(line))
                self.by_location.setdefault(key, []).append(decl)
                symbol = elem.get('mangled-name')
                if symbol:
                    self.by_symbol.setdefault(symbol, decl)
            pushed_name = elem.tag in _SCOPE_TAGS and bool(name)
            if pushed_name:
                names.append(name)
            pushed_class = elem.tag in _CLASS_TAGS
            if pushed_class:
                classes.append(filepath)
            stack.append((pushed_name, pushed_class))


def public_tails(installed: list[str]) -> set[str]:
    """Every '/'-suffix of the installed header paths."""
    tails = set()
    for path in installed:
        parts = [p for p in path.strip().split('/') if p and p != '.']
        for i in range(len(parts)):
            tails.add('/'.join(parts[i:]))
    return tails


def is_public(decl: Decl | None, tails: set[str]) -> bool:
    """False only for declarations known to live in a header nobody installs.

    Member functions are judged by their class, since constructors and
    destructors carry the .cc location. Free functions carry the .cc
    location of their definition: they can't be told apart and count.
    """
    path = decl and (decl.scope_filepath or decl.filepath)
    if not path:
        return True
    tail = path.rsplit('/include/', 1)[1] if '/include/' in path else path
    if tail in tails:
        return True
    return not path.endswith(_HEADER_SUFFIXES)


def _named_in(qname: str, text: str) -> bool:
    return re.search(rf'(?<![\w:]){re.escape(qname)}(?![\w:])', text) is not None


def locate(entry: Entry, base: AbiIndex, pr: AbiIndex) -> Decl | None:
    """The declaration an entry refers to, or None when not sure."""
    if entry.change == 'removed':
        return base.by_symbol.get(entry.symbol) if entry.symbol else None
    if entry.change == 'added':
        return pr.by_symbol.get(entry.symbol) if entry.symbol else None
    candidates = pr.by_location.get(entry.loc, []) if entry.loc else []
    if len(candidates) > 1:
        candidates = [d for d in candidates if _named_in(d.qname, entry.name)]
    return candidates[0] if len(candidates) == 1 else None


def check_library(lib_dir: Path, base_tails: set[str], pr_tails: set[str]) -> LibResult:
    lib_dir = Path(lib_dir)

    def result(verdict, note, counted=(), private=(), raw=''):
        return LibResult(lib_dir.name, verdict, note, list(counted), list(private), raw)

    failed = lib_dir / 'abidw.failed'
    if failed.exists():
        return result('error', (failed.read_text().splitlines() or ['abidw failed'])[0])
    has_base, has_pr = (lib_dir / 'base.abi').exists(), (lib_dir / 'pr.abi').exists()
    if has_base and not has_pr:
        return result('incompatible', 'library removed')
    if has_pr and not has_base:
        return result('compatible', 'library added')
    if not has_base:
        return result('error', 'no ABI dumps')
    rc_file, txt_file = lib_dir / 'abidiff.rc', lib_dir / 'abidiff.txt'
    if not rc_file.exists():
        return result('error', 'abidiff did not run')
    rc = int(rc_file.read_text().strip())
    raw = txt_file.read_text() if txt_file.exists() else ''
    if rc & 3:
        return result('error', f'abidiff failed (exit {rc})', raw=raw)
    report = parse_leaf_report(raw)
    base, pr = AbiIndex(lib_dir / 'base.abi'), AbiIndex(lib_dir / 'pr.abi')
    # Without debug info abidiff sees no declarations and, with
    # --no-unreferenced-symbols, reports nothing at all
    for side, index in (('base', base), ('PR', pr)):
        if index.elf_functions and not index.debug_functions:
            return result('error', f'no debug info in the {side} library (build with -g)',
                          raw=raw)
    counted, private = [], []
    for entry in report.entries:
        decl = locate(entry, base, pr)
        tails = base_tails if entry.change == 'removed' else pr_tails
        public = is_public(decl, tails)
        (counted if public else private).append((entry, decl))
    # abidiff says the ABI changed (bits 4/8) but nothing could be read
    if not report.understood or (rc & 12 and not report.entries):
        return result('incompatible', 'report not understood', counted, private, raw)
    breaking = any(entry.change in ('removed', 'changed') for entry, _ in counted)
    return result('incompatible' if breaking else 'compatible', '', counted, private, raw)


def overall(results: list[LibResult]) -> str:
    verdicts = {r.verdict for r in results}
    if not results or 'error' in verdicts:
        return 'error'
    return 'incompatible' if 'incompatible' in verdicts else 'compatible'


_GITHUB = re.compile(r'^https://github\.com/([^/]+)/([^/]+?)(?:\.git)?/?$')


def _github(repo: str) -> str | None:
    m = _GITHUB.match(repo)
    return f'https://github.com/{m.group(1)}/{m.group(2)}' if m else None


def source_link(decl: Decl, repo: str, commit: str,
                source_prefixes: list[str]) -> tuple[str, str | None]:
    """Text 'path:line' for a declaration, and its GitHub URL when there is one."""
    path = decl.filepath or ''
    prefixes = (prefix.rstrip('/') + '/' for prefix in source_prefixes)
    rel = next((path[len(prefix):] for prefix in prefixes if path.startswith(prefix)), None)
    shown = f'{rel or path}:{decl.line}'
    url = _github(repo)
    if rel is None or url is None:
        return shown, None
    return shown, f'{url}/blob/{commit}/{rel}#L{decl.line}'


def _e(text) -> str:
    return html.escape(str(text))


def _location(entry: Entry, decl: Decl | None, ctx: ReportContext) -> str:
    if decl is None:
        return _e(f'{entry.loc[0]}:{entry.loc[1]}') if entry.loc else ''
    on_base = entry.change == 'removed'
    shown, url = source_link(decl, ctx.base_repo if on_base else ctx.src_repo,
                             ctx.base_commit if on_base else ctx.src_commit, ctx.source_prefixes)
    return f'<a href="{_e(url)}">{_e(shown)}</a>' if url else _e(shown)


def _commit(repo: str, commit: str) -> str:
    url = _github(repo)
    return f'<a href="{_e(url)}/commit/{_e(commit)}">{_e(commit)}</a>' if url else _e(commit)


def _entry_html(entry: Entry, decl: Decl | None, ctx: ReportContext) -> str:
    out = [f'<li><b>{_e(entry.change)} {_e(entry.kind)}</b> <code>{_e(entry.name)}</code>']
    location = _location(entry, decl, ctx)
    if location:
        out.append(f'<br>{location}')
    if entry.details:
        out.append('<pre>' + _e('\n'.join(entry.details)) + '</pre>')
    if entry.impacted:
        label = f'affects {len(entry.impacted)} interface{"s" if len(entry.impacted) > 1 else ""}'
        items = '<ul>' + ''.join(f'<li><code>{_e(i)}</code></li>' for i in entry.impacted) + '</ul>'
        if len(entry.impacted) > 10:
            out.append(f'<details><summary>{label}</summary>{items}</details>')
        else:
            out.append(f'<p>{label}:</p>{items}')
    out.append('</li>')
    return ''.join(out)


def _sort_key(pair):
    entry = pair[0]
    return (entry.kind != 'type', ('removed', 'changed', 'added').index(entry.change))


def _counts(result: LibResult) -> dict[str, int]:
    counts = {'removed': 0, 'changed': 0, 'added': 0}
    for entry, _ in result.counted:
        counts[entry.change] += 1
    return counts


def render_html(results: list[LibResult], ctx: ReportContext) -> str:
    """The report page: plain HTML, no scripts, readable without CSS."""
    title = f'API_ABI report: {_e(ctx.lib_name)}'
    out = ['<!DOCTYPE html>', '<html><head><meta charset="utf-8">',
           f'<title>{title}</title></head><body>', f'<h1>{title}</h1>',
           f'<p>Base: {_e(ctx.base_repo)} {_e(ctx.dest_branch)} @ '
           f'{_commit(ctx.base_repo, ctx.base_commit)}<br>'
           f'PR: {_e(ctx.src_repo)} {_e(ctx.src_branch)} @ '
           f'{_commit(ctx.src_repo, ctx.src_commit)}, merged into the base</p>',
           f'<h2>Verdict: {_e(overall(results).upper())}</h2>']
    if not results:
        out.append('<p>No shared libraries were compared.</p>')
    else:
        out.append('<table border="1"><tr><th>library</th><th>verdict</th><th>removed</th>'
                   '<th>changed</th><th>added</th><th>note</th></tr>')
        for r in results:
            c = _counts(r)
            out.append(f'<tr><td><a href="#{_e(r.name)}">{_e(r.name)}</a></td>'
                       f'<td>{_e(r.verdict)}</td><td>{c["removed"]}</td><td>{c["changed"]}</td>'
                       f'<td>{c["added"]}</td><td>{_e(r.note)}</td></tr>')
        out.append('</table>')
    for r in results:
        out.append(f'<h2 id="{_e(r.name)}">{_e(r.name)}: {_e(r.verdict.upper())}</h2>')
        if r.note:
            out.append(f'<p>{_e(r.note)}</p>')
        if r.counted:
            out.append('<ol>' + ''.join(_entry_html(e, d, ctx)
                                        for e, d in sorted(r.counted, key=_sort_key)) + '</ol>')
        elif r.verdict == 'compatible':
            out.append('<p>No ABI changes in the public interfaces.</p>')
        if r.private:
            out.append(f'<details><summary>Private exported symbols (not counted): '
                       f'{len(r.private)}</summary><p>Declared in headers that are not '
                       'installed.</p><ol>'
                       + ''.join(_entry_html(e, d, ctx) for e, d in r.private) + '</ol></details>')
        if r.raw:
            out.append(f'<details><summary>Full abidiff output</summary><pre>{_e(r.raw)}</pre>'
                       '</details>')
    out.append('</body></html>')
    return '\n'.join(out) + '\n'


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    for flag in ('work-dir', 'out-dir', 'lib-name', 'dest-branch', 'src-branch', 'base-repo',
                 'base-commit', 'src-repo', 'src-commit'):
        parser.add_argument(f'--{flag}', required=True)
    parser.add_argument('--source-prefix', required=True, action='append',
                        help='a directory the sources were built in; may be repeated')
    args = parser.parse_args(argv)
    ctx = ReportContext(args.lib_name, args.dest_branch, args.src_branch, args.base_repo,
                        args.base_commit, args.src_repo, args.src_commit, args.source_prefix)
    work = Path(args.work_dir)
    tails = {}
    for side in ('base', 'pr'):
        headers = work / f'{side}.headers'
        tails[side] = public_tails(headers.read_text().split()) if headers.exists() else set()
    results = []
    for lib_dir in sorted(d for d in work.iterdir() if d.is_dir()) if work.is_dir() else []:
        # Without the header lists every member function would look private
        if not tails['base'] or not tails['pr']:
            results.append(LibResult(lib_dir.name, 'error', 'installed header list missing',
                                     [], [], ''))
            continue
        try:
            results.append(check_library(lib_dir, tails['base'], tails['pr']))
        except Exception as exc:  # one broken library must not hide the others
            traceback.print_exc()
            results.append(LibResult(lib_dir.name, 'error', f'checker failed: {exc}', [], [], ''))
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'compat_report.html').write_text(render_html(results, ctx))
    verdict = overall(results)
    (out / 'verdict').write_text(verdict + '\n')
    print(f'ABI checker verdict: {verdict}')
    for r in results:
        print(f'  {r.name}: {r.verdict} {r.note}'.rstrip())
    return 0


if __name__ == '__main__':
    sys.exit(main())
