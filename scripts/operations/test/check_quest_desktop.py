"""Loopback test with synthetic pixels. Run with the njord-quest venv."""
import asyncio
from pathlib import Path
import sys
from unittest.mock import patch

from aiohttp import ClientSession
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import quest_desktop


async def check():
    source = "videotestsrc is-live=true ! video/x-raw,width=640,height=360"
    if "--xvfb" in sys.argv:
        with patch("builtins.input", return_value="0"):
            source = quest_desktop.select_x11()
    url = asyncio.get_running_loop().create_future()
    viewer = RTCPeerConnection(RTCConfiguration(iceServers=[]))
    with patch.object(quest_desktop, "show", url.set_result):
        server = asyncio.create_task(quest_desktop.serve(source, "127.0.0.1", 28917))
        try:
            base, key = (await url).split("#")
            async with ClientSession() as client:
                assert (await client.post(base + "offer")).status == 403
                receiver = viewer.addTransceiver("video", direction="recvonly").receiver
                await viewer.setLocalDescription(await viewer.createOffer())
                headers = {"Authorization": "Bearer " + key}
                response = await client.post(base + "offer", data=viewer.localDescription.sdp, headers=headers)
                assert response.status == 200
                assert (await client.post(base + "offer", headers=headers)).status == 409
                await viewer.setRemoteDescription(RTCSessionDescription(await response.text(), "answer"))
                first = await receiver.track.recv()
                second = await receiver.track.recv()
                assert (first.width, first.height) == (640, 360) and second.pts > first.pts
                await viewer.close()
                await server
        finally:
            await viewer.close()
            server.cancel()
            await asyncio.gather(server, return_exceptions=True)


if __name__ == "__main__":
    asyncio.run(asyncio.wait_for(check(), 15))
