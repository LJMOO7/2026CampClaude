"""Exercise the real Gradle fetch task in isolated projects against a local HTTP server."""
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import threading
import time
import unittest
import zipfile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / 'gradle/field-picker.gradle'


def archive(omit=None):
    files = {'pather.html': '<html>picker</html>', 'pather.js': 'console.log("picker")',
             'pather-fields/fields.json': json.dumps({'Test': {'image': 'field.jpg'}}),
             'pather-fields/field.jpg': 'image fixture'}
    stream = io.BytesIO()
    with zipfile.ZipFile(stream, 'w') as output:
        for name, text in files.items():
            if name != omit:
                output.writestr('field-picker-fixture/' + name, text)
    return stream.getvalue()


class FetchTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.project = Path(self.tmp.name)
        self.deploy = self.project / 'src/main/deploy'
        self.body = archive()
        self.delay = 0
        self.requests = 0
        fixture = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                fixture.requests += 1
                self.send_response(200)
                self.end_headers()
                time.sleep(fixture.delay)
                try:
                    self.wfile.write(fixture.body)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def log_message(self, *_args):
                pass

        self.server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)
        # Substitute only the remote address, keeping the production task unchanged.
        script = SCRIPT.read_text().replace(
            'https://codeload.github.com/LJMOO7/field-picker/zip/${fieldPickerCommit}',
            f'http://127.0.0.1:{self.server.server_port}/archive.zip')
        (self.project / 'field-picker.gradle').write_text(script)
        (self.project / 'settings.gradle').write_text("rootProject.name = 'fetch-fixture'\n")
        (self.project / 'build.gradle').write_text("apply from: 'field-picker.gradle'\n")

    def run_task(self, offline=False, success=True):
        result = subprocess.run(
            [str(ROOT / 'gradlew'), '-p', str(self.project), 'fetchFieldPicker',
             '--console=plain', *(['--offline'] if offline else [])],
            text=True, capture_output=True, timeout=45, env=os.environ.copy())
        output = result.stdout + result.stderr
        self.assertEqual(result.returncode == 0, success, output)
        return output

    def snapshot(self):
        return {str(p.relative_to(self.deploy)): p.read_bytes()
                for p in self.deploy.rglob('*') if p.is_file()}

    def test_downloads_and_repairs_each_missing_asset_offline(self):
        self.run_task()
        expected = self.snapshot()
        for name in ('pather.html', 'pather.js', 'pather-fields/fields.json', 'pather-fields/field.jpg'):
            with self.subTest(name=name):
                (self.deploy / name).unlink()
                self.run_task(offline=True)
                self.assertEqual(self.snapshot(), expected)
        self.assertEqual(self.requests, 1)

    def test_complete_offline_copy_needs_no_network(self):
        self.run_task()
        expected = self.snapshot()
        self.run_task(offline=True)
        self.assertEqual(self.snapshot(), expected)
        self.assertEqual(self.requests, 1)

    def test_offline_without_copy_fails_without_network(self):
        self.assertIn('No complete field picker', self.run_task(offline=True, success=False))
        self.assertEqual(self.requests, 0)

    def test_bad_zip_preserves_all_existing_assets_and_stamp(self):
        self.run_task()
        (self.deploy / 'field-picker.version').write_text('previous working version\n')
        expected = self.snapshot()
        for p in (self.project / 'build/field-picker').glob('*.zip'):
            p.unlink()
        self.body = b'not a zip archive'
        self.assertIn('Keeping the existing complete', self.run_task())
        self.assertEqual(self.snapshot(), expected)

    def test_missing_manifest_image_preserves_working_copy(self):
        self.run_task()
        (self.deploy / 'field-picker.version').write_text('previous working version\n')
        expected = self.snapshot()
        for p in (self.project / 'build/field-picker').glob('*.zip'):
            p.unlink()
        self.body = archive(omit='pather-fields/field.jpg')
        self.assertIn('Keeping the existing complete', self.run_task())
        self.assertEqual(self.snapshot(), expected)

    def test_stalled_response_times_out(self):
        self.delay = 8
        self.assertIn('Read timed out', self.run_task(success=False))

    def test_local_copy_preserved_and_incomplete_local_copy_rejected(self):
        self.run_task()
        (self.deploy / 'field-picker.version').write_text('local copy of test\n')
        expected = self.snapshot()
        self.run_task(offline=True)
        self.assertEqual(self.snapshot(), expected)
        (self.deploy / 'pather.js').unlink()
        self.assertIn('Local field picker is incomplete', self.run_task(offline=True, success=False))
        self.assertEqual(self.requests, 1)


if __name__ == '__main__':
    unittest.main()
