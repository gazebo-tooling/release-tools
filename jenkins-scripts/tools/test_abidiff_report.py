#!/usr/bin/env python3
"""
Unit tests for abidiff_report.py

The fixtures in test_abidiff_report_data/ come from generate.bash there: a
small library built like the ABI job builds gz libraries (source in
/tmp/mylib, a generated header in /tmp/build/include), dumped with abidw and
compared with abidiff --leaf-changes-only on Ubuntu noble.
"""

import os
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import abidiff_report as ar

DATA = Path(__file__).parent / 'test_abidiff_report_data'
LIB = 'libmylib.so'


def leaf_text(scenario):
    return (DATA / scenario / LIB / 'abidiff.txt').read_text()


def tails(scenario, side):
    return ar.public_tails((DATA / scenario / f'{side}.headers').read_text().split())


def check(scenario, lib_dir=None):
    return ar.check_library(lib_dir or DATA / scenario / LIB,
                            tails(scenario, 'base'), tails(scenario, 'pr'))


def find(entries, kind, change, name):
    found = [e for e in entries if (e.kind, e.change, e.name) == (kind, change, name)]
    assert len(found) == 1, f'{kind} {change} {name}: {len(found)} matches'
    return found[0]


def names(pairs):
    return [entry.name for entry, _ in pairs]


class TestParseLeafReport(unittest.TestCase):

    def test_parse_breaks_counts(self):
        report = ar.parse_leaf_report(leaf_text('breaks'))
        self.assertEqual(report.counts, {
            'functions_removed': 2, 'functions_changed': 2, 'functions_added': 2,
            'variables_removed': 1, 'variables_changed': 0, 'variables_added': 0,
            'types_changed': 2})
        self.assertTrue(report.understood)
        self.assertEqual(len(report.entries), 9)

    def test_parse_breaks_entries(self):
        entries = ar.parse_leaf_report(leaf_text('breaks')).entries
        add = find(entries, 'function', 'removed', 'function int mylib::Add(int, int)')
        self.assertEqual(add.symbol, '_ZN5mylib3AddEii')
        area = find(entries, 'function', 'changed',
                    'method virtual double mylib::Shape::Area() const')
        self.assertEqual(area.loc, ('mylib.hh', 11))
        model = find(entries, 'type', 'changed', 'struct mylib::Model')
        self.assertEqual(model.loc, ('Model.hh', 4))
        self.assertEqual(model.impacted, ['function int mylib::ModelId(const mylib::Model&)'])
        counter = find(entries, 'variable', 'removed', 'int mylib::counter')
        self.assertEqual(counter.symbol, '_ZN5mylib7counterE')

    def test_parse_var_changed(self):
        report = ar.parse_leaf_report(leaf_text('var_changed'))
        self.assertTrue(report.understood)
        self.assertEqual(len(report.entries), 1)
        counter = find(report.entries, 'variable', 'changed', 'long int mylib::counter')
        self.assertEqual(counter.loc, ('mylib.hh', 5))

    def test_parse_same_empty(self):
        report = ar.parse_leaf_report(leaf_text('same'))
        self.assertEqual(report.entries, [])
        self.assertEqual(set(report.counts.values()), {0})
        self.assertTrue(report.understood)

    def test_parse_filtered_types(self):
        # Real format: the note goes before 'leaf type changed'
        report = ar.parse_leaf_report(leaf_text('enum_append'))
        self.assertTrue(report.understood)
        self.assertEqual((report.counts['types_changed'], report.entries), (0, []))

    def test_parse_filtered_added(self):
        # Real format: the note goes after 'Added function'
        report = ar.parse_leaf_report(leaf_text('added_filtered'))
        self.assertTrue(report.understood)
        self.assertEqual((report.counts['functions_added'], report.counts['variables_added']),
                         (0, 1))

    def test_parse_symbol_aliases(self):
        report = ar.parse_leaf_report(leaf_text('private_ctor'))
        self.assertEqual([e.symbol for e in report.entries],
                         ['_ZN5mylib6RunnerC2Ei', '_ZN5mylib6RunnerC2El'])

    def test_parse_filtered_suffix(self):
        text = ('Removed/Changed/Added functions summary: 0 Removed, 1 Changed (2 filtered out),'
                ' 0 Added function\n\n'
                '1 function with some sub-type change:\n\n'
                "  [C] 'function int mylib::F(int)' at mylib.hh:3:1 has some sub-type changes:\n"
                "    return type changed:\n")
        report = ar.parse_leaf_report(text)
        self.assertTrue(report.understood)
        self.assertEqual(report.counts['functions_changed'], 1)

    def test_parse_unknown_top_line(self):
        report = ar.parse_leaf_report('ELF SONAME changed\n' + leaf_text('breaks'))
        self.assertFalse(report.understood)

    def test_parse_count_mismatch(self):
        text = ''.join(line for line in leaf_text('breaks').splitlines(keepends=True)
                       if "[D] 'function int mylib::Add(int, int)'" not in line)
        self.assertFalse(ar.parse_leaf_report(text).understood)

    def test_parse_operator_template_name(self):
        name = ('function std::ostream& gz::math::operator<<(std::ostream&, '
                'const gz::math::Vector3<double>&)')
        text = ('Removed/Changed/Added functions summary: 1 Removed, 0 Changed, 0 Added function\n\n'
                '1 Removed function:\n\n'
                f"  [D] '{name}'    {{_ZN2gz4mathlsERSoRKNS0_7Vector3IdEE}}\n")
        report = ar.parse_leaf_report(text)
        self.assertTrue(report.understood)
        entry = find(report.entries, 'function', 'removed', name)
        self.assertEqual(entry.symbol, '_ZN2gz4mathlsERSoRKNS0_7Vector3IdEE')


class TestAbiIndex(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.pr = ar.AbiIndex(DATA / 'breaks' / LIB / 'pr.abi')

    def test_index_member_function(self):
        self.assertEqual(self.pr.by_symbol['_ZN5mylib6Runner4StepEl'],
                         ar.Decl('mylib::Runner::Step', '/tmp/mylib/src/private.hh', 3,
                                 '/tmp/mylib/src/private.hh'))

    def test_index_free_function(self):
        self.assertEqual(self.pr.by_symbol['_ZN5mylib3AddEll'],
                         ar.Decl('mylib::Add', '/tmp/mylib/src/lib.cc', 7, None))

    def test_index_collision(self):
        qnames = {d.qname for d in self.pr.by_location[('Model.hh', 4)]}
        self.assertLessEqual({'mylib::Model', 'mylib::components::Model'}, qnames)


class TestPublic(unittest.TestCase):

    def test_public_tails(self):
        result = ar.public_tails(['mylib1/mylib/Model.hh'])
        for tail in ('mylib/Model.hh', 'Model.hh', 'mylib1/mylib/Model.hh'):
            self.assertIn(tail, result)

    def test_is_public(self):
        pub = tails('breaks', 'pr')
        decl = lambda path, scope=None: ar.Decl('x', path, 1, scope)
        self.assertTrue(ar.is_public(decl('/tmp/mylib/include/mylib/Model.hh'), pub))
        self.assertTrue(ar.is_public(decl('/tmp/build/include/mylib/config.hh'), pub))
        self.assertTrue(ar.is_public(decl('/tmp/mylib/src/lib.cc'), pub))
        self.assertTrue(ar.is_public(None, pub))
        self.assertFalse(ar.is_public(decl('/tmp/mylib/src/private.hh'), pub))
        self.assertFalse(ar.is_public(
            decl('/tmp/mylib/src/lib.cc', '/tmp/mylib/src/private.hh'), pub))


class TestLocate(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.base = ar.AbiIndex(DATA / 'breaks' / LIB / 'base.abi')
        cls.pr = ar.AbiIndex(DATA / 'breaks' / LIB / 'pr.abi')
        cls.entries = ar.parse_leaf_report(leaf_text('breaks')).entries

    def test_locate_collision(self):
        model = find(self.entries, 'type', 'changed', 'struct mylib::Model')
        self.assertEqual(ar.locate(model, self.base, self.pr).filepath,
                         '/tmp/mylib/include/mylib/Model.hh')

    def test_locate_unknown_symbol(self):
        entry = ar.Entry('function', 'removed', 'function int mylib::Gone()', '_Zunknown',
                         None, [], [])
        self.assertIsNone(ar.locate(entry, self.base, self.pr))


class TestCheckLibrary(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def copy(self, scenario):
        lib_dir = Path(self.tmp) / LIB
        shutil.copytree(DATA / scenario / LIB, lib_dir)
        return lib_dir

    def test_same(self):
        result = check('same')
        self.assertEqual(result.verdict, 'compatible')
        self.assertEqual(result.counted, [])

    def test_additions(self):
        result = check('additions')
        self.assertEqual(result.verdict, 'compatible')
        self.assertEqual([e.change for e, _ in result.counted], ['added', 'added'])

    def test_private_only(self):
        result = check('private_only')
        self.assertEqual(result.verdict, 'compatible')
        self.assertEqual(result.counted, [])
        self.assertEqual(len(result.private), 2)
        for name in names(result.private):
            self.assertIn('mylib::Runner::Step', name)

    def test_var_changed(self):
        self.assertEqual(check('var_changed').verdict, 'incompatible')

    def test_breaks(self):
        result = check('breaks')
        self.assertEqual(result.verdict, 'incompatible')
        self.assertEqual(sorted(names(result.private)), [
            'method int mylib::Runner::Step(int)', 'method int mylib::Runner::Step(long int)'])
        counted = names(result.counted)
        for name in ('function int mylib::Add(int, int)',
                     'function int mylib::Add(long int, long int)',
                     'method virtual double mylib::Shape::Area() const',
                     'method virtual double mylib::Shape::Perimeter() const',
                     'int mylib::counter', 'struct mylib::Model', 'struct mylib::Config'):
            self.assertIn(name, counted)

    def test_enum_append(self):
        self.assertEqual(check('enum_append').verdict, 'compatible')

    def test_added_filtered(self):
        result = check('added_filtered')
        self.assertEqual(result.verdict, 'compatible')
        self.assertEqual(names(result.counted), ['int mylib::added_var'])

    def test_private_member(self):
        # An exported class declared in a header nobody installs
        result = check('private_member')
        self.assertEqual(result.verdict, 'compatible')
        self.assertEqual(names(result.private), ['class mylib::Runner'])

    def test_private_ctor(self):
        result = check('private_ctor')
        self.assertEqual(result.verdict, 'compatible')
        self.assertEqual(sorted(names(result.private)), [
            'method mylib::Runner::Runner(int)', 'method mylib::Runner::Runner(long int)'])

    def test_public_ctor_removed(self):
        result = check('public_ctor_removed')
        self.assertEqual(result.verdict, 'incompatible')
        [(entry, decl)] = result.counted
        self.assertEqual(entry.symbol, '_ZN5mylib5ShapeC2Ei')
        # Constructor clones carry the .cc location; the class gives the header
        self.assertEqual((decl.filepath, decl.line), ('/tmp/mylib/src/lib.cc', 8))
        self.assertEqual(decl.scope_filepath, '/tmp/mylib/include/mylib/mylib.hh')

    def test_no_debug_info(self):
        # Without debug info abidiff hides the removed function and exits 0
        result = check('no_debug_info')
        self.assertEqual(result.verdict, 'error')
        self.assertIn('no debug info', result.note)

    def test_abidw_failed(self):
        lib_dir = self.copy('same')
        (lib_dir / 'abidw.failed').write_text('abidw failed on /usr/local/x/lib/libmylib.so\n')
        self.assertEqual(check('same', lib_dir).verdict, 'error')

    def test_abidiff_error(self):
        lib_dir = self.copy('same')
        (lib_dir / 'abidiff.rc').write_text('1\n')
        self.assertEqual(check('same', lib_dir).verdict, 'error')

    def test_library_removed(self):
        lib_dir = self.copy('same')
        for name in ('pr.abi', 'abidiff.txt', 'abidiff.rc'):
            (lib_dir / name).unlink()
        result = check('same', lib_dir)
        self.assertEqual((result.verdict, result.note), ('incompatible', 'library removed'))

    def test_library_added(self):
        lib_dir = self.copy('same')
        for name in ('base.abi', 'abidiff.txt', 'abidiff.rc'):
            (lib_dir / name).unlink()
        result = check('same', lib_dir)
        self.assertEqual((result.verdict, result.note), ('compatible', 'library added'))

    def test_empty_report_with_change_bit(self):
        lib_dir = self.copy('same')
        (lib_dir / 'abidiff.rc').write_text('4\n')
        result = check('same', lib_dir)
        self.assertEqual((result.verdict, result.note), ('incompatible', 'report not understood'))

    def test_removed_symbol_not_in_dump(self):
        lib_dir = self.copy('breaks')
        txt = lib_dir / 'abidiff.txt'
        txt.write_text(txt.read_text().replace('{_ZN5mylib3AddEii}', '{_Zunknown}'))
        result = check('breaks', lib_dir)
        self.assertEqual(result.verdict, 'incompatible')
        [(entry, decl)] = [p for p in result.counted
                           if p[0].name == 'function int mylib::Add(int, int)']
        self.assertIsNone(decl)


class TestOverall(unittest.TestCase):

    def result(self, verdict):
        return ar.LibResult('lib.so', verdict, '', [], [], '')

    def test_overall(self):
        self.assertEqual(ar.overall([]), 'error')
        self.assertEqual(ar.overall([self.result('compatible')]), 'compatible')
        self.assertEqual(ar.overall([self.result('compatible'), self.result('incompatible')]),
                         'incompatible')
        self.assertEqual(ar.overall([self.result('incompatible'), self.result('error')]), 'error')


REPO = 'https://github.com/gazebosim/mylib.git'


class TestSourceLink(unittest.TestCase):

    MODEL = ar.Decl('mylib::Model', '/tmp/mylib/include/mylib/Model.hh', 4, None)

    def test_source_link_github(self):
        self.assertEqual(ar.source_link(self.MODEL, REPO, 'abc123', ['/tmp/mylib']), (
            'include/mylib/Model.hh:4',
            'https://github.com/gazebosim/mylib/blob/abc123/include/mylib/Model.hh#L4'))
        self.assertEqual(
            ar.source_link(self.MODEL, 'https://github.com/someone/mylib', 'abc123', ['/tmp/mylib']),
            ('include/mylib/Model.hh:4',
             'https://github.com/someone/mylib/blob/abc123/include/mylib/Model.hh#L4'))

    def test_source_link_no_link(self):
        self.assertEqual(
            ar.source_link(self.MODEL, 'git@github.com:someone/mylib.git', 'abc123', ['/tmp/mylib']),
            ('include/mylib/Model.hh:4', None))
        self.assertIsNone(
            ar.source_link(self.MODEL, 'https://gitlab.com/x/mylib.git', 'abc123', ['/tmp/mylib'])[1])
        config = ar.Decl('mylib::Config', '/tmp/build/include/mylib/config.hh', 4, None)
        self.assertEqual(ar.source_link(config, REPO, 'abc123', ['/tmp/mylib']),
                         ('/tmp/build/include/mylib/config.hh:4', None))
        other = ar.Decl('x', '/tmp/mylib_other/x.hh', 2, None)
        self.assertEqual(ar.source_link(other, REPO, 'abc123', ['/tmp/mylib']),
                         ('/tmp/mylib_other/x.hh:2', None))

    def test_source_link_any_prefix(self):
        # The build moves to the container workspace with the compiler cache
        ws = ar.Decl('mylib::Model', '/home/jenkins/ws/mylib/include/mylib/Model.hh', 4, None)
        for decl in (self.MODEL, ws):
            self.assertEqual(
                ar.source_link(decl, REPO, 'abc123', ['/tmp/mylib', '/home/jenkins/ws/mylib']),
                ('include/mylib/Model.hh:4',
                 'https://github.com/gazebosim/mylib/blob/abc123/include/mylib/Model.hh#L4'))


class TestRender(unittest.TestCase):

    def test_render_escapes(self):
        name = ('function std::ostream& gz::math::operator<<(std::ostream&, '
                'const gz::math::Vector3<double>&)')
        entry = ar.Entry('function', 'removed', name, '_ZN2gz4mathlsERSoRKNS0_7Vector3IdEE', None)
        result = ar.LibResult('libgz-math8.so', 'incompatible', '', [(entry, None)], [], name)
        ctx = ar.ReportContext('gz-math', 'gz-math8', 'feature', REPO, 'base111', REPO, 'pr222',
                               ['/tmp/gz-math'])
        html = ar.render_html([result], ctx)
        self.assertIn('operator&lt;&lt;', html)
        self.assertIn('Vector3&lt;double&gt;', html)
        self.assertNotIn('operator<<', html)
        self.assertNotIn('<script', html)


class TestMain(unittest.TestCase):

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.work, self.out = self.tmp / 'work', self.tmp / 'out'

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def run_main(self, scenario=None, prefixes=('/tmp/mylib',)):
        if scenario:
            shutil.copytree(DATA / scenario, self.work)
        args = ['--work-dir', str(self.work), '--out-dir', str(self.out),
                '--lib-name', 'mylib', '--dest-branch', 'mylib1', '--src-branch', 'feature',
                '--base-repo', REPO, '--base-commit', 'base111',
                '--src-repo', REPO, '--src-commit', 'pr222']
        for prefix in prefixes:
            args += ['--source-prefix', prefix]
        rc = ar.main(args)
        self.assertEqual(rc, 0)
        return ((self.out / 'verdict').read_text(),
                (self.out / 'compat_report.html').read_text())

    def test_main_breaks(self):
        verdict, html = self.run_main('breaks')
        self.assertEqual(verdict, 'incompatible\n')
        self.assertIn('API_ABI report: mylib', html)
        self.assertIn('INCOMPATIBLE', html)
        self.assertIn('https://github.com/gazebosim/mylib/blob/pr222/include/mylib/Model.hh#L4', html)
        self.assertNotIn('components/Model.hh#L4', html)
        self.assertIn('https://github.com/gazebosim/mylib/blob/base111/src/lib.cc#L7', html)
        self.assertIn('/tmp/build/include/mylib/config.hh:4', html)
        self.assertNotIn('config.hh#L', html)
        self.assertIn('Private exported symbols (not counted): 2', html)
        self.assertIn('mylib::Runner::Step', html)
        self.assertIn('Full abidiff output', html)

    def test_main_source_prefixes(self):
        # Every --source-prefix counts, not only the last one
        html = self.run_main('breaks', ('/tmp/mylib', '/home/jenkins/ws/mylib'))[1]
        self.assertIn('https://github.com/gazebosim/mylib/blob/pr222/include/mylib/Model.hh#L4', html)

    def test_main_compatible(self):
        self.assertEqual(self.run_main('additions')[0], 'compatible\n')

    def test_main_empty_work_dir(self):
        self.work.mkdir()
        (self.work / 'base.headers').write_text('mylib1/mylib/mylib.hh\n')
        (self.work / 'pr.headers').write_text('mylib1/mylib/mylib.hh\n')
        verdict, html = self.run_main()
        self.assertEqual(verdict, 'error\n')
        self.assertIn('API_ABI report: mylib', html)

    def test_main_missing_headers(self):
        shutil.copytree(DATA / 'breaks', self.work)
        (self.work / 'pr.headers').unlink()
        self.assertEqual(self.run_main()[0], 'error\n')
        (self.work / 'pr.headers').write_text('')
        self.assertEqual(self.run_main()[0], 'error\n')


if __name__ == '__main__':
    unittest.main()
