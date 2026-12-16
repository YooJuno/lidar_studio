#!/usr/bin/env python3
"""Exercise promotion boundaries without changing a GitHub repository."""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from publish_release import find_release, publish

SHA = 'a' * 40


class FakeGitHub:
    def __init__(self, folder, *, tag_sha=None, published=False, missing_upload=False, corrupt_upload=False):
        self.folder, self.tag_sha, self.published = folder, tag_sha, published
        self.missing_upload, self.corrupt_upload = missing_upload, corrupt_upload
        self.calls = []; self.created = False; self.uploaded = False

    def run(self, *args, allow_missing=False):
        self.calls.append(args)
        if args[0] == 'api':
            path = next(a for a in args if a.startswith('repos/'))
            if '/git/ref/tags/' in path:
                return {'object': {'sha': self.tag_sha, 'type': 'commit'}} if self.tag_sha else None
            if path.endswith('/git/refs'):
                self.tag_sha = SHA; return {}
            if path.endswith('/releases') and '--method' in args:
                request = json.loads(Path(args[args.index('--input') + 1]).read_text())
                if request['draft'] is not True: raise AssertionError('Release must start as a draft')
                self.created = True
                return {'id': 123, 'draft': True}
            if '/releases?' in path or path.endswith('/releases/123'):
                if not self.created and not self.published: return []
                assets = [{'name': p.name, 'size': p.stat().st_size,
                           'digest': 'sha256:' + hashlib.sha256(p.read_bytes()).hexdigest()}
                          for p in self.folder.iterdir() if p.is_file()] if self.uploaded else []
                if self.missing_upload: assets = assets[:-1]
                if self.corrupt_upload and assets: assets[0]['digest'] = 'sha256:' + '0' * 64
                release = {'id': 123, 'tag_name': 'v0.2.53', 'draft': not self.published,
                           'html_url': 'https://example.test/release', 'assets': assets}
                return [release] if '/releases?' in path else release
        if args[:2] == ('release', 'upload'): self.uploaded = True
        if args[:2] == ('release', 'edit'): self.published = True
        return ''


class ReleasePublishTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(); self.addCleanup(self.temporary.cleanup)
        self.folder = Path(self.temporary.name)
        for name in ['Ubuntu22.04-x86_64-standalone.deb', 'Ubuntu24.04-x86_64-standalone.deb',
                     'Ubuntu24.04-x86_64-jazzy.deb', 'Windows-AMD64-Setup.exe', 'Windows-AMD64.zip',
                     'Darwin-arm64.dmg']:
            (self.folder / ('lidar_studio-0.2.53-' + name)).write_bytes(('package ' + name).encode())

    def publish(self, gh):
        return publish(self.folder, 'owner/repo', SHA, '0.2.53', 'v0.2.53', 'https://example.test/run', gh)

    def test_assets_and_checksums_are_verified_before_publishing(self):
        gh = FakeGitHub(self.folder); self.publish(gh)
        create = next(i for i, c in enumerate(gh.calls) if '--method' in c and c[-2] == '--input')
        upload = next(i for i, c in enumerate(gh.calls) if c[:2] == ('release', 'upload'))
        edit = next(i for i, c in enumerate(gh.calls) if c[:2] == ('release', 'edit'))
        self.assertLess(create, upload); self.assertLess(upload, edit)
        self.assertIn('--latest', gh.calls[edit])
        checksums = (self.folder / 'SHA256SUMS').read_text().splitlines()
        self.assertEqual(len(checksums), 6)
        self.assertTrue(any(line.endswith('-Windows-AMD64-Setup.exe') for line in checksums))
        self.assertTrue(gh.published)

    def test_missing_platform_never_creates_a_tag_or_release(self):
        next(self.folder.glob('*Ubuntu22.04*.deb')).unlink(); gh = FakeGitHub(self.folder)
        with self.assertRaises(ValueError): self.publish(gh)
        self.assertEqual(gh.calls, [])

    def test_redundant_archive_cannot_be_published(self):
        (self.folder / 'lidar_studio-0.2.53-Darwin-arm64.zip').write_bytes(b'redundant archive')
        gh = FakeGitHub(self.folder)
        with self.assertRaises(ValueError):
            self.publish(gh)
        self.assertEqual(gh.calls, [])

    def test_windows_portable_build_does_not_satisfy_the_installer_requirement(self):
        next(self.folder.glob('*Windows-AMD64-Setup.exe')).unlink(); gh = FakeGitHub(self.folder)
        with self.assertRaisesRegex(ValueError, 'Windows-AMD64-Setup.exe'): self.publish(gh)
        self.assertEqual(gh.calls, [])

    def test_missing_or_corrupt_upload_keeps_the_release_a_draft(self):
        for options in [dict(missing_upload=True), dict(corrupt_upload=True)]:
            with self.subTest(options=options):
                gh = FakeGitHub(self.folder, **options)
                with self.assertRaises(RuntimeError): self.publish(gh)
                self.assertTrue(gh.created); self.assertFalse(gh.published)

    def test_existing_tag_cannot_be_moved(self):
        gh = FakeGitHub(self.folder, tag_sha='b' * 40)
        with self.assertRaises(ValueError): self.publish(gh)
        self.assertFalse(gh.created)

    def test_published_rerun_does_not_replace_assets_or_mark_old_release_latest(self):
        gh = FakeGitHub(self.folder, tag_sha=SHA, published=True); self.publish(gh)
        self.assertFalse(any(c[0] == 'release' for c in gh.calls))

    def test_failed_draft_can_be_resumed(self):
        gh = FakeGitHub(self.folder, tag_sha=SHA); gh.created = True; self.publish(gh)
        self.assertFalse(any('--method' in c and any(a.endswith('/releases') for a in c) for c in gh.calls))
        self.assertTrue(gh.published)

    def test_draft_lookup_checks_later_pages(self):
        class Pages:
            def run(self, *args):
                if args[-1].endswith('page=1'):
                    return [{'tag_name': f'v1.0.{i}'} for i in range(100)]
                return [{'tag_name': 'v0.2.53', 'id': 123, 'draft': True}]
        self.assertEqual(find_release(Pages(), 'repos/owner/repo', 'v0.2.53')['id'], 123)


if __name__ == '__main__':
    unittest.main()
