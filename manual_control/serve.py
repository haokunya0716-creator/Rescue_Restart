"""Serve this project's manual driving page and bridge it to a selected COM port."""

import asyncio
from contextlib import suppress
from pathlib import Path
import re

from aiohttp import WSMsgType, web
import serial
from serial.tools import list_ports

from User_gx.App_Protocol.vision_protocol import decode_frame, encode_frame

HOST = "127.0.0.1"
HTTP_PORT = 8767
COM_DEVICE = re.compile(r"COM([1-9][0-9]*)")
CONTROL_COMMAND = 0x30
MAX_CONTROL_SPEED_CODE = 253
ASSETS = {
    "/": "index.html",
    "/index.html": "index.html",
    "/app.mjs": "app.mjs",
    "/protocol.mjs": "protocol.mjs",
    "/style.css": "style.css",
}
WEB_ROOT = Path(__file__).resolve().parent


def available_ports():
    ports = []
    for device in list_ports.comports():
        name = device.device.upper()
        if COM_DEVICE.fullmatch(name):
            ports.append({"device": name, "description": device.description or ""})
    return sorted(ports, key=lambda port: int(port["device"][3:]))


def open_port(name):
    port = serial.Serial(baudrate=115200, timeout=0.02, write_timeout=0.1)
    port.port = name
    port.dtr = False
    port.rts = False
    port.open()
    return port


def read_port(port):
    return port.read(min(port.in_waiting, 4096) or 1)


def control_sequence(packet):
    if len(packet) != 14:
        raise ValueError("Invalid control frame size")
    command, sequence, payload = decode_frame(packet)
    keys, speed_code, frame, pitch = payload
    if command != CONTROL_COMMAND or keys > 0x0F or speed_code > MAX_CONTROL_SPEED_CODE or frame > 2 or pitch > 2:
        raise ValueError("Invalid control frame")
    return sequence


async def notify_error(socket, message):
    if not socket.closed:
        with suppress(ConnectionError):
            await socket.send_json({"type": "error", "message": message})


async def forward_status(socket, port):
    try:
        while not socket.closed:
            data = await asyncio.to_thread(read_port, port)
            if data and not socket.closed:
                await socket.send_bytes(data)
    except serial.SerialException:
        await notify_error(socket, f"{port.port} 串口读取中断")
        await socket.close()
    except ConnectionError:
        await socket.close()


class SerialBridge:
    def __init__(self, http_port):
        self.authority = f"{HOST}:{http_port}"
        self.socket = None

    async def page(self, request):
        if request.host != self.authority or request.path not in ASSETS:
            raise web.HTTPNotFound()
        return web.FileResponse(WEB_ROOT / ASSETS[request.path], headers={"Cache-Control": "no-store"})

    async def ports(self, request):
        if request.host != self.authority:
            raise web.HTTPForbidden()
        ports = await asyncio.to_thread(available_ports)
        return web.json_response(ports, headers={"Cache-Control": "no-store"})

    async def control(self, request):
        if request.host != self.authority or request.headers.get("Origin") != f"http://{self.authority}":
            raise web.HTTPForbidden()
        socket = web.WebSocketResponse(timeout=0.2, compress=False, max_msg_size=32)
        await socket.prepare(request)
        if self.socket is not None:
            await notify_error(socket, "另一个遥控页面正在使用串口")
            await socket.close()
            return socket

        self.socket = socket
        port = None
        reader = None
        last_sequence = 0
        name = request.query.get("port", "").upper()
        try:
            if not COM_DEVICE.fullmatch(name):
                await notify_error(socket, "请先选择串口")
                return socket
            devices = await asyncio.to_thread(available_ports)
            if not any(device["device"] == name for device in devices):
                await notify_error(socket, f"未找到 {name}，请刷新串口列表")
                return socket
            port = await asyncio.to_thread(open_port, name)
            await socket.send_json({"type": "opened"})
            reader = asyncio.create_task(forward_status(socket, port))
            async for message in socket:
                if message.type != WSMsgType.BINARY:
                    continue
                try:
                    last_sequence = control_sequence(message.data)
                except ValueError:
                    await notify_error(socket, "控制帧无效")
                    break
                if await asyncio.to_thread(port.write, message.data) != len(message.data):
                    raise serial.SerialTimeoutException("Incomplete control frame")
                # 浏览器只等待本机写串口完成，STM32 回包由读取任务独立转发。
                await socket.send_json({"type": "written"})
        except serial.SerialException:
            if port is None:
                devices = await asyncio.to_thread(available_ports)
                message = (
                    f"{name} 无法打开，请检查是否被其他程序占用"
                    if any(device["device"] == name for device in devices)
                    else f"未找到 {name}，请刷新串口列表"
                )
            else:
                message = f"{name} 串口写入中断"
            await notify_error(socket, message)
        except ConnectionError:
            pass
        finally:
            try:
                if port is not None:
                    stop = encode_frame(CONTROL_COMMAND, (last_sequence + 1) & 0xFF, bytes(4))
                    with suppress(serial.SerialException):
                        await asyncio.to_thread(port.write, stop)
                await socket.close()
                if reader is not None:
                    await reader
            finally:
                if port is not None:
                    await asyncio.to_thread(port.close)
                self.socket = None
        return socket

    async def shutdown(self, _app):
        if self.socket is not None:
            await self.socket.close()


def create_app(http_port=HTTP_PORT):
    bridge = SerialBridge(http_port)
    app = web.Application()
    app.router.add_get("/ports", bridge.ports)
    app.router.add_get("/serial", bridge.control)
    for path in ASSETS:
        app.router.add_get(path, bridge.page)
    app.on_shutdown.append(bridge.shutdown)
    return app


if __name__ == "__main__":
    print(f"Project: {WEB_ROOT.parent}", flush=True)
    print(f"Control page: http://{HOST}:{HTTP_PORT}/   Serial: select COM port on the page (115200, 8N1)", flush=True)
    web.run_app(create_app(), host=HOST, port=HTTP_PORT, access_log=None)
