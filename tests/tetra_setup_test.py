"""Installer regressions: offline cache, failed downloads and archive boundaries."""
import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch
import zipfile

SPEC = importlib.util.spec_from_file_location(
    'tetra_setup', Path(__file__).resolve().parents[1] / 'scripts/setup_tetra.py')
setup = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(setup)


class InstallerTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='tetra-installer-test-')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.deps = self.root / '.deps/tetra'
        for name, value in [('ROOT', self.root), ('DEPS', self.deps)]:
            context = patch.object(setup, name, value)
            context.start()
            self.addCleanup(context.stop)
        self.archive = self.root / 'backup.zip'
        with zipfile.ZipFile(self.archive, 'w') as archive:
            archive.writestr('C-CODE/DECODER.C', b'/* fixture */\r\n')
            archive.writestr('C-WORD/REFERENCE.DOC', b'not a compiler input')
        context = patch.object(setup, 'CODEC_SHA256', setup.sha256(self.archive))
        context.start()
        self.addCleanup(context.stop)

    def test_local_backup_and_cached_archive_never_access_network(self):
        with patch.object(setup, 'run', side_effect=AssertionError('network used')):
            installed = setup.ensure_archive(self.archive)
            self.assertEqual(installed.read_bytes(), self.archive.read_bytes())
            self.assertEqual(setup.ensure_archive(), installed)

    def test_bad_backup_is_rejected_without_overwriting_good_cache(self):
        installed = setup.ensure_archive(self.archive)
        original = installed.read_bytes()
        invalid = self.root / 'wrong.zip'
        invalid.write_bytes(b'wrong archive')
        with self.assertRaisesRegex(RuntimeError, 'Checksum'):
            setup.ensure_archive(invalid)
        self.assertEqual(installed.read_bytes(), original)

    def test_failed_or_wrong_download_never_becomes_a_cached_archive(self):
        with patch.object(setup, 'run', side_effect=subprocess.CalledProcessError(22, 'curl')):
            with self.assertRaises(subprocess.CalledProcessError):
                setup.ensure_archive()
        self.assertEqual(list(self.deps.iterdir()), [])
        with patch.object(setup, 'run'):  # curl returns success but writes no valid ZIP
            with self.assertRaisesRegex(RuntimeError, 'Checksum'):
                setup.ensure_archive()
        self.assertEqual(list(self.deps.iterdir()), [])

    def test_extraction_normalizes_code_and_rejects_traversal(self):
        destination = self.root / 'extract'
        setup.extract_codec(self.archive, destination)
        self.assertEqual((destination / 'c-code/decoder.c').read_bytes(), b'/* fixture */\n')
        self.assertFalse((destination / 'c-word').exists())
        with zipfile.ZipFile(self.archive, 'w') as archive:
            archive.writestr('../outside.c', b'bad')
        with self.assertRaisesRegex(RuntimeError, 'Percorso non sicuro'):
            setup.extract_codec(self.archive, destination)
        self.assertFalse((self.root / 'outside.c').exists())

    def test_missing_or_changed_codec_files_are_rebuilt_from_cache(self):
        patches = self.root / 'third_party/tetra-demod/src/decoder/etsi_codec-patches'
        patches.mkdir(parents=True)
        (patches / 'series').write_text('')
        setup.ensure_archive(self.archive)
        with patch.object(setup, 'CODEC_FILES', ('decoder',)), patch.object(
                setup, 'run', side_effect=AssertionError('network or patch invoked')):
            codec = setup.prepare_codec(self.archive)
            code = codec / 'c-code/decoder.c'
            code.write_bytes(b'corrupted')
            setup.prepare_codec(self.archive)
            self.assertEqual(code.read_bytes(), b'/* fixture */\n')
            code.unlink()
            setup.prepare_codec(self.archive)
            self.assertTrue(code.is_file())


class BundledSourcesTest(unittest.TestCase):
    def test_bundled_sources_match_the_manifest_without_a_dependency_checkout(self):
        setup.verify_sources()
        manifest = json.loads((setup.ROOT / 'third_party/tetra-sources.json').read_text())
        for component in manifest['components']:
            self.assertEqual(len(component['revision']), 40)
            for entry in component['files']:
                self.assertNotIn('/codec/', entry['path'])
                self.assertNotIn('.zip', entry['path'])
                self.assertNotIn('.git/', entry['path'])


if __name__ == '__main__':
    unittest.main()
