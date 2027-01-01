"""Run on Ground with /usr/bin/python3 -I check_wifi.py on the Deco LAN."""
import json
import os
from pathlib import Path
import pty
import signal
import socket
import ssl
import subprocess
from urllib.error import HTTPError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

import cv2
import numpy as np

master, slave = pty.openpty()
server = subprocess.Popen(['../rosnet-quest-test.sh', '--ar', '--demo', '--wifi', '--port', '0'],
                          cwd=Path(__file__).resolve().parent, stdout=slave)
os.close(slave)
try:
    signal.alarm(12)
    with os.fdopen(master) as terminal:
        url = terminal.readline().strip()
        assert url.startswith('https://192.168.1.1:')
        rows = []
        for line in terminal:
            blocks = line.rstrip('\r\n').removeprefix('\033[30;107m').removesuffix('\033[0m')
            rows.extend([[255 if c in white else 0 for c in blocks] for white in ('▄ ', '▀ ')])
            if len(rows) >= len(blocks):
                break
        image = np.array(rows, dtype=np.uint8).repeat(8,0).repeat(8,1)
        decoded, _ = cv2.wechat_qrcode_WeChatQRCode().detectAndDecode(image)
        assert list(decoded) == [url]
        base, token = url.split('#')
        pem = Path.home() / '.config/njord/quest-ar/wifi.pem'
        assert not pem.stat().st_mode & 0o077
        ctx = ssl.create_default_context(cafile=str(pem))
        address = urlsplit(base)
        with socket.create_connection((address.hostname, address.port), timeout=2):
            assert urlopen(base, context=ctx, timeout=2).status == 200
        for endpoint in ('state','network','map','splats','vessel.urdf','front.jpg','rear.jpg'):
            try:
                urlopen(base+endpoint, context=ctx)
            except HTTPError as exc:
                assert exc.code == 403
            else:
                raise AssertionError('Missing token accepted')
        req = Request(base+'state', headers={'Authorization':'Bearer '+token})
        assert json.load(urlopen(req, context=ctx))['demo']
        for headers in ({}, {'Authorization':'Bearer '+token}):
            try:
                urlopen(Request(base+'mission',data=b'{"action":"list"}',headers=headers),context=ctx)
            except HTTPError as exc:
                assert exc.code == 403
            else:
                raise AssertionError('Read-only session accepted mission request')
        event = Request(base+'xr-event',data=b'{"stage":"test","reason":""}')
        try:
            urlopen(event, context=ctx)
        except HTTPError as exc:
            assert exc.code == 403
        else:
            raise AssertionError('Unauthenticated XR report accepted')
        event.add_header('Authorization','Bearer '+token)
        assert urlopen(event, context=ctx).status == 204
        print('PASS QR, TLS, authentication, demo, XR diagnostics')
finally:
    signal.alarm(0)
    server.send_signal(signal.SIGINT)
    server.wait(timeout=5)
