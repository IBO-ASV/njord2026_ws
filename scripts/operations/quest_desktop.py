"""View one locally approved Wayland or X11 screen on the isolated Ground LAN.

Setup: uv venv --system-site-packages --python /usr/bin/python3 ~/.local/share/njord-quest
       uv pip install --python ~/.local/share/njord-quest/bin/python aiortc aiohttp
"""
import asyncio
import os
from pathlib import Path
import re
import secrets
import subprocess

import av
import dbus
from dbus.mainloop.glib import DBusGMainLoop
import gi
import numpy as np
from aiohttp import web
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription, VideoStreamTrack

from quest_qr import show

gi.require_version("Gst", "1.0")
from gi.repository import GLib, Gst

Gst.init(None)
HOST = "192.168.1.1"
PORT = 8767


def select_x11():
    monitors = subprocess.check_output(["xrandr", "--listactivemonitors"], text=True)
    print(monitors)
    choice = input("Quest に共有するモニターの番号を入力してください（空欄でキャンセル）> ").strip()
    for line in monitors.splitlines():
        match = re.match(r"\s*(\d+): .*? (\d+)/\d+x(\d+)/\d+\+(\d+)\+(\d+)", line)
        if match and choice == match[1]:
            w, h, x, y = map(int, match.groups()[1:])
            return (f"ximagesrc show-pointer=true use-damage=false startx={x} starty={y} "
                    f"endx={x+w-1} endy={y+h-1} ! video/x-raw,framerate=30/1")
    raise SystemExit("モニターが選択されなかったため、画面共有を終了しました。")


def select_screen():
    bus = dbus.SessionBus(mainloop=DBusGMainLoop())
    desktop = bus.get_object("org.freedesktop.portal.Desktop", "/org/freedesktop/portal/desktop")
    portal = dbus.Interface(desktop, "org.freedesktop.portal.ScreenCast")
    loop = GLib.MainLoop()

    def request(method, *args, **options):
        result = []

        def response(code, data):
            if code == 0:
                result.append(data)
            loop.quit()

        token = "quest_" + secrets.token_hex(8)
        sender = bus.get_unique_name()[1:].replace(".", "_")
        path = f"/org/freedesktop/portal/desktop/request/{sender}/{token}"
        match = bus.add_signal_receiver(response, "Response", "org.freedesktop.portal.Request",
                                        "org.freedesktop.portal.Desktop", path)
        try:
            method(*args, dict(options, handle_token=token))
            loop.run()
        finally:
            match.remove()
        if not result:
            raise SystemExit("画面共有をキャンセルしました。")
        return result[0]

    session = request(portal.CreateSession, session_handle_token="quest_" + secrets.token_hex(8))
    handle = dbus.ObjectPath(session["session_handle"])
    request(portal.SelectSources, handle, types=dbus.UInt32(3), cursor_mode=dbus.UInt32(2))
    node, _ = request(portal.Start, handle, "")["streams"][0]
    fd = portal.OpenPipeWireRemote(handle, dbus.Dictionary(signature="sv")).take()
    return bus, handle, fd, int(node)


class Desktop(VideoStreamTrack):
    def __init__(self, sink):
        super().__init__()
        self.sink = sink

    async def recv(self):
        pts, base = await self.next_timestamp()
        while self.readyState == "live":
            sample = self.sink.emit("try-pull-sample", 0)
            if sample is None:
                await asyncio.sleep(.01)
                continue
            caps = sample.get_caps().get_structure(0)
            w, h = caps.get_value("width"), caps.get_value("height")
            buf = sample.get_buffer()
            pixels = np.frombuffer(buf.extract_dup(0, buf.get_size()), np.uint8)
            frame = av.VideoFrame.from_ndarray(pixels.reshape(h, -1, 4)[:, :w], format="bgra")
            frame.pts, frame.time_base = pts, base
            return frame
        raise asyncio.CancelledError


async def serve(source, host=HOST, port=PORT, session=None):
    pipeline = Gst.parse_launch(source + " ! videoconvert ! video/x-raw,format=BGRA "
                                "! appsink name=screen max-buffers=1 drop=true sync=false")
    done = asyncio.Event()
    peer = RTCPeerConnection(RTCConfiguration(iceServers=[]))
    key = secrets.token_urlsafe(24)
    claimed_at = None

    @peer.on("connectionstatechange")
    def changed():
        if peer.connectionState in ("failed", "closed"):
            done.set()

    async def offer(request):
        nonlocal claimed_at
        if not secrets.compare_digest(request.headers.get("Authorization", "").encode(),
                                      ("Bearer " + key).encode()):
            raise web.HTTPForbidden()
        sdp = await request.text()
        if claimed_at is not None:
            raise web.HTTPConflict()
        claimed_at = asyncio.get_running_loop().time()
        try:
            await peer.setRemoteDescription(RTCSessionDescription(sdp, "offer"))
            peer.addTrack(Desktop(pipeline.get_by_name("screen")))
            await peer.setLocalDescription(await peer.createAnswer())
            return web.Response(text=peer.localDescription.sdp)
        except Exception:
            done.set()
            raise

    async def viewer(request):
        return web.FileResponse(Path(__file__).with_name("quest_desktop.html"),
                                headers={"Cache-Control": "no-store", "Referrer-Policy": "no-referrer"})

    app = web.Application(client_max_size=65536)
    app.router.add_get("/", viewer)
    app.router.add_post("/offer", offer)
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    try:
        await web.TCPSite(runner, host, port).start()
        if session:
            bus, handle = session
            bus.add_signal_receiver(lambda: done.set(), "Closed", "org.freedesktop.portal.Session",
                                    "org.freedesktop.portal.Desktop", handle)
        pipeline.set_state(Gst.State.PLAYING)
        print("QuestでQRコードを読み取ってください。画面共有を終了するには Ctrl+C を押します。")
        show(f"http://{host}:{port}/#{key}")
        context = GLib.MainContext.default()
        while not done.is_set():
            if (claimed_at is not None and peer.connectionState != "connected"
                    and asyncio.get_running_loop().time() - claimed_at > 30):
                break
            while context.pending():
                context.iteration(False)
            msg = pipeline.get_bus().pop_filtered(Gst.MessageType.ERROR | Gst.MessageType.EOS)
            if msg:
                if msg.type == Gst.MessageType.ERROR:
                    raise SystemExit(msg.parse_error()[0].message)
                break
            await asyncio.sleep(.1)
    finally:
        pipeline.set_state(Gst.State.NULL)
        await peer.close()
        await runner.cleanup()


def main():
    session_type = os.getenv("XDG_SESSION_TYPE")
    if session_type == "x11" or (not session_type and not os.getenv("WAYLAND_DISPLAY") and os.getenv("DISPLAY")):
        asyncio.run(serve(select_x11()))
        return
    bus, handle, fd, node = select_screen()
    try:
        asyncio.run(serve(f"pipewiresrc fd={fd} path={node} keepalive-time=100", session=(bus, handle)))
    finally:
        os.close(fd)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
