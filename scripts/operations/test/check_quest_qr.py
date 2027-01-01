"""Run with /usr/bin/python3 -I to use the system OpenCV build."""
import os
from pathlib import Path
import subprocess
import tempfile

import cv2
import numpy as np


def test_quest_qr():
    launcher = Path(__file__).resolve().parents[1] / "rosnet-quest-test.sh"
    url = "http://192.168.1.1:8766/"
    key = "012345abcdef"
    with tempfile.TemporaryDirectory() as tmp:
        service = Path(tmp) / "rosnet-quest-test"
        service.mkdir()
        (service / "access").write_text(f"Quest  {url}#panel\nROSNET_KEY  {key}\n{url}\n")
        stub = Path(tmp) / "systemctl"
        stub.write_text("#!/bin/sh\nexit 0\n")
        stub.chmod(0o700)
        env = dict(os.environ, XDG_RUNTIME_DIR=tmp, PATH=tmp + ":/usr/bin")
        output = subprocess.check_output([launcher], env=env, text=True)
        assert key not in output
        assert key in subprocess.check_output([launcher, "--key"], env=env, text=True)

    rows = []
    for line in output.splitlines():
        if line.startswith("\033[30;107m"):
            cells = line.removeprefix("\033[30;107m").removesuffix("\033[0m")
            rows.extend([[255 if c in white else 0 for c in cells] for white in ("▄ ", "▀ ")])
    image = np.array(rows, dtype=np.uint8).repeat(10, 0).repeat(10, 1)
    decoded, _ = cv2.wechat_qrcode_WeChatQRCode().detectAndDecode(image)
    assert list(decoded) == [url + "#panel?key=" + key]


if __name__ == "__main__":
    test_quest_qr()
