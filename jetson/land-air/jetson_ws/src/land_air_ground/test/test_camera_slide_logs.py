"""Offline checks for selecting and filtering a slide's sensor log."""
import contextlib
import io
import json
import os
from pathlib import Path
import tempfile
import unittest
from zipfile import ZipFile

from land_air_ground.camera_slide_logs import pack


class SlideLogs(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name)
        self.src = self.home/'land-air-camera/slide-test.json'
        self.src.parent.mkdir()
        self.src.write_text(json.dumps(dict(schema='d435i-slide-v1', trace={'poses': [[400.], [433.]]})))
        self.now = self.src.stat().st_mtime
        cfg = self.home/'d435i_vio_runs/run-axwlfc2n/review40.yaml'
        cfg.parent.mkdir(parents=True)
        cfg.write_text('try_zupt: true # comment\ntrack_frequency: 40.0\nfilepath: private\n')
        self.out = self.src.with_name('slide-test-logs.zip')

    def session(self, name, ago):
        run = self.home/'.ros/handheld'/name
        run.mkdir(parents=True)
        header = run/'pose-header.log'
        header.write_text('frame_id: global\n')
        os.utime(header, (self.now-ago, self.now-ago))
        (run/'camera.log').write_text('Device Serial No: private\n[cam] Open profile: Depth FPS: 15\n')
        (run/'vio.log').write_text('private\n[vio] [ZUPT]: accepted 1\n[vio] q_GtoI = 0\n')
        return run

    def test_matching_and_filter(self):
        self.session('run-old', 250)
        self.session('run-match', 85)
        self.session('run-after', -30)
        with contextlib.redirect_stdout(io.StringIO()):
            pack(self.home, self.src.stem)
        with ZipFile(self.out) as z:
            info = json.loads(z.read('info.json'))
            self.assertEqual(info['run'], 'run-match')
            self.assertEqual(info['zupt_accepted'], 1)
            self.assertEqual(info['logged_poses'], 1)
            self.assertEqual(info['current_settings'], ['try_zupt: true', 'track_frequency: 40.0'])
            self.assertIn(b'FPS: 15', z.read('profiles.txt'))
            for name in z.namelist():
                self.assertNotIn(b'private', z.read(name))

    def test_missing_or_ambiguous(self):
        self.session('run-prior-boot', 1000)
        self.session('run-too-late', 6)
        with self.assertRaises(ValueError):
            pack(self.home, self.src.name)
        self.session('run-a', 100)
        self.session('run-b', 100)
        with self.assertRaises(ValueError):
            pack(self.home, self.src.name)
        self.assertFalse(self.out.exists())

    def test_missing_log_does_not_replace_existing_export(self):
        run = self.session('run-empty', 150)
        (run/'vio.log').write_text('private\n')
        self.out.write_bytes(b'original')
        with self.assertRaises(ValueError):
            pack(self.home, self.src.name)
        self.assertEqual(self.out.read_bytes(), b'original')
        with self.assertRaises(ValueError):
            pack(self.home, '../slide-test')
