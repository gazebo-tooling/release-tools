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
"""

from __future__ import annotations

import os
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

COUNT_KEYS = ('functions_removed', 'functions_changed', 'functions_added',
              'variables_removed', 'variables_changed', 'variables_added',
              'types_changed')

_FILTERED = r'(?: \(\d+ filtered out\))?'
_SUMMARY = re.compile(
    rf'^Removed/Changed/Added (functions|variables) summary: (\d+) Removed{_FILTERED}, '
    rf'(\d+) Changed{_FILTERED}, (\d+) Added{_FILTERED} (?:function|variable)s?$')
_SUMMARY_TYPES = re.compile(rf'^Changed leaf types summary: (\d+) leaf types? changed{_FILTERED}$')
_SUMMARY_LEAF = re.compile(r'^Leaf changes summary: ')
_SECTION = re.compile(r'^\d+ (Removed|Added|Changed) (function|variable)s?:$')
_SECTION_SUBTYPE = re.compile(r'^\d+ (function|variable)s? with some sub-type change:$')
_TYPE_START = re.compile(r"^'(.*) at ([^:']+):(\d+):\d+' changed:$")
_REMOVED_ADDED = re.compile(r"^  \[([DA])\] '(.*)'(?:\s+\{([^}]+)\})?$")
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
        names = []      # names of the enclosing namespaces/classes
        classes = []    # files of the enclosing classes
        stack = []      # per open element: (pushed a name, pushed a class)
        # A gz-sim dump is tens of MB: stream it, never build the whole tree
        for event, elem in ET.iterparse(path, events=('start', 'end')):
            if event == 'end':
                pushed_name, pushed_class = stack.pop()
                if pushed_name:
                    names.pop()
                if pushed_class:
                    classes.pop()
                elem.clear()
                continue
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
    counted, private = [], []
    for entry in report.entries:
        decl = locate(entry, base, pr)
        tails = base_tails if entry.change == 'removed' else pr_tails
        public = entry.kind == 'type' or is_public(decl, tails)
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
