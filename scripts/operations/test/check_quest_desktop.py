"""NVENC loopback test with synthetic pixels. Run with the njord-quest venv."""
import asyncio
from pathlib import Path
import sys
from unittest.mock import patch

from aiohttp import ClientSession
from aiortc import RTCConfiguration, RTCPeerConnection, RTCSessionDescription

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import quest_desktop


async def check(width, height, expected):
    source = f"videotestsrc is-live=true ! video/x-raw,width={width},height={height}"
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
                answer = await response.text()
                assert "H264/90000" in answer and "VP8/90000" not in answer
                await viewer.setRemoteDescription(RTCSessionDescription(answer, "answer"))
                first = await receiver.track.recv()
                second = await receiver.track.recv()
                assert (first.width, first.height) == expected and second.pts - first.pts >= 4400
                await viewer.close()
                await server
        finally:
            await viewer.close()
            server.cancel()
            await asyncio.gather(server, return_exceptions=True)


if __name__ == "__main__":
    asyncio.run(asyncio.wait_for(check(640, 360, (640, 360)), 15))
    if "--xvfb" not in sys.argv:
        asyncio.run(asyncio.wait_for(check(2880, 1800, (1152, 720)), 15))
