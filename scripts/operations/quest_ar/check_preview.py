"""Smoke-test the map landing page with WebGL disabled, on loopback only."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import numpy as np

chrome = shutil.which('google-chrome') or shutil.which('chromium')
if not chrome:
    raise SystemExit('Chrome or Chromium required')
with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp)/'map.pcd'
    with path.open('wb') as f:
        f.write(b'FIELDS x y z\nTYPE F F F\nSIZE 4 4 4\nCOUNT 1 1 1\nPOINTS 200\nDATA binary\n')
        np.arange(600, dtype='<f4').tofile(f)
    server = subprocess.Popen([sys.executable, '-s', str(Path(__file__).with_name('server.py')),
                               '--demo', '--map', str(path), '--port', '0'],
                              stdout=subprocess.PIPE, text=True)
    try:
        url = server.stdout.readline().strip()
        assert url.startswith('http://127.0.0.1:')
        page = subprocess.check_output([chrome, '--headless', '--disable-webgl',
                                        '--user-data-dir='+tmp, '--virtual-time-budget=5000',
                                        '--dump-dom', url], text=True, timeout=20)
        assert '>接続済み · 地図 200 点</span>' in page
        assert '<main id="lite">' in page and '<footer hidden' in page
        print('PASS 2D preview without WebGL')
    finally:
        server.terminate()
        server.wait(timeout=5)
