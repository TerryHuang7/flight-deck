#!/usr/bin/env python3
"""Development-only USB bridge: lets the page drive a Crazyradio from a browser
without WebUSB (Firefox, or a headless test browser).

The page's JavaScript is unchanged except for the USB transport: dev/bridge-device.js
implements the few WebUSB calls crazyradio.js makes and forwards each one over a
WebSocket to this process, which performs it on the real dongle with pyusb (the same
library cflib uses). So a test through the bridge exercises the page's real radio,
link, CRTP, log, param and diagnostics code against a real Crazyflie.

Safety: this process inspects every radio packet. Of the packets that can make a
motor turn it passes only the page's own: arm/disarm, the stop setpoint, hover
setpoints in place at 0 to 1 m or moving slowly (keyboard driving: up to 0.3 m/s and
45 deg/s, at 0.3 to 1 m), and the emergency stop. Memory passes for reads only (deck identity chips, deck memory). It refuses
the old commander port, every other generic setpoint, the high-level commander,
every other localization packet (external pose, the emergency-stop watchdog), other
platform commands, memory writes, the supervisor port, and
the parameter commands that write by name or to EEPROM. It is a second, independent
interlock behind the page's own (js/safety.js), which also allows arming only after
Take off's checks. Parameter writes by id are passed through: refusing the motor
parameters needs the TOC, which the page's interlock has.

It listens on 127.0.0.1 only and accepts pages from --origin only (browsers do not
apply CORS to WebSockets, so without this any website could reach the radio).

usage:
  python3 dev/usb_bridge.py [--port 8766] [--origin http://127.0.0.1:8765]
then open http://127.0.0.1:8765/?bridge=ws://127.0.0.1:8766
"""
import argparse
import asyncio
import base64
import json
import math
import struct
import sys

import usb.core
import usb.util
import websockets

CRADIO_VID = 0x1915
CRADIO_PID = 0x7777
USB_TIMEOUT_MS = 1000

# CRTP ports (cflib crtpstack.CRTPPort)
PORT_PARAM, PORT_MEM, PORT_LOCALIZATION, PORT_GENERIC_COMMANDER, PORT_PLATFORM, PORT_LINK = 0x02, 0x04, 0x06, 0x07, 0x0D, 0x0F
MEM_INFO_CH, MEM_READ_CH, MEM_READ_MAX = 0, 1, 24  # crtp_mem.c; channel 2 (write) is refused
REFUSED_PORTS = {
    0x03: 'commander (attitude setpoints)',
    0x08: 'high-level commander (take-off, go-to)',
    0x09: 'supervisor commands',
}
EMERGENCY_STOP = bytes([3])  # localization generic channel, type 3 (cflib send_emergency_stop)
STOP_SETPOINT = bytes([0])  # generic commander type 0 (cflib send_stop_setpoint)
HOVER_TYPE, HOVER_LEN = 5, 17  # generic commander type 5: vx, vy, yaw rate, z as float32 LE
MAX_HOVER_Z_M = 1.0  # js/safety.js MAX_HOVER_Z_M
DRIVE_SPEED, DRIVE_YAW_DPS, DRIVE_MIN_Z = 0.3, 45.0, 0.3  # js/safety.js DRIVE_LIMITS
EPS = 1e-3  # float32 rounding
PARAM_MISC_CHANNEL = 3
PARAM_MISC_REFUSED = {0: 'set by name', 3: 'persistent store (EEPROM)', 5: 'persistent clear (EEPROM)'}


def refusal(packet: bytes):
    """Why this outgoing radio packet must not be sent, or None if it may."""
    if not packet:
        return None
    header = packet[0]
    port, channel = (header >> 4) & 0x0F, header & 0x03
    if port == PORT_LINK:
        return None  # link-layer: null packets, safelink handshake
    if port in REFUSED_PORTS:
        return f'CRTP port {port} ({REFUSED_PORTS[port]})'
    payload = packet[1:]
    if port == PORT_MEM:
        if channel == MEM_INFO_CH and len(payload) <= 2 and payload[:1] in (bytes([1]), bytes([2])):
            return None  # number of memories, details of one
        if channel == MEM_READ_CH and len(payload) == 6 and 1 <= payload[5] <= MEM_READ_MAX:
            return None  # a read
        return f'memory channel {channel} (only reads pass: the EEPROM holds the radio settings)'
    if port == PORT_LOCALIZATION:
        if channel == 1 and payload == EMERGENCY_STOP:
            return None
        return 'localization packet other than the emergency stop (external pose, emergency-stop watchdog)'
    if port == PORT_PLATFORM:
        if channel == 1:
            return None  # version queries
        if channel == 0 and len(payload) == 2 and payload[0] == 1 and payload[1] in (0, 1):
            return None  # arm / disarm
        return f'platform channel {channel} command (continuous wave, crash recovery, app channel)'
    if port == PORT_GENERIC_COMMANDER:
        if channel == 0 and payload == STOP_SETPOINT:
            return None
        if channel == 0 and len(payload) == HOVER_LEN and payload[0] == HOVER_TYPE:
            vx, vy, yawrate, z = struct.unpack('<ffff', payload[1:])
            if vx == 0 and vy == 0 and yawrate == 0 and 0 <= z <= MAX_HOVER_Z_M:
                return None
            if (math.hypot(vx, vy) <= DRIVE_SPEED + EPS and abs(yawrate) <= DRIVE_YAW_DPS + EPS
                    and DRIVE_MIN_Z - EPS <= z <= MAX_HOVER_Z_M):
                return None
            return f'hover setpoint too fast, too low or too high (vx {vx}, vy {vy}, yaw rate {yawrate}, z {z:.2f})'
        return f'generic commander channel {channel} type {payload[0] if payload else None} (only stop and hover pass)'
    if port == PORT_PARAM and channel == PARAM_MISC_CHANNEL and len(packet) > 1 and packet[1] in PARAM_MISC_REFUSED:
        return f'parameter command {PARAM_MISC_REFUSED[packet[1]]}'
    return None


class Dongle:
    def __init__(self):
        self.dev = None

    def info(self):
        dev = usb.core.find(idVendor=CRADIO_VID, idProduct=CRADIO_PID)
        if dev is None:
            raise RuntimeError('No Crazyradio (1915:7777) on USB')
        bcd = dev.bcdDevice
        try:
            name = usb.util.get_string(dev, dev.iProduct)
        except (usb.core.USBError, ValueError):
            name = None
        usb.util.dispose_resources(dev)
        return {'vendorId': dev.idVendor, 'productId': dev.idProduct, 'productName': name,
                'deviceVersionMajor': bcd >> 8, 'deviceVersionMinor': (bcd >> 4) & 0x0F,
                'deviceVersionSubminor': bcd & 0x0F}

    def open(self):
        if self.dev is not None:
            return
        dev = usb.core.find(idVendor=CRADIO_VID, idProduct=CRADIO_PID)
        if dev is None:
            raise RuntimeError('No Crazyradio (1915:7777) on USB')
        dev.set_configuration(1)
        usb.util.claim_interface(dev, 0)
        self.dev = dev

    def close(self):
        if self.dev is None:
            return
        try:
            usb.util.release_interface(self.dev, 0)
        except usb.core.USBError:
            pass
        usb.util.dispose_resources(self.dev)
        self.dev = None

    def ctrl_out(self, request, value, index, data):
        # WebUSB {requestType: 'vendor', recipient: 'device'}, host-to-device = 0x40
        return self.dev.ctrl_transfer(0x40, request, value, index, data, timeout=USB_TIMEOUT_MS)

    def write(self, ep, data):
        why = refusal(data)
        if why:
            raise PermissionError(f'usb_bridge refused to transmit: {why}')
        return self.dev.write(ep, data, timeout=USB_TIMEOUT_MS)

    def read(self, ep, length):
        return bytes(self.dev.read(0x80 | ep, length, timeout=USB_TIMEOUT_MS))

    def xfer(self, ep, data, length):
        self.write(ep, data)
        return self.read(ep, length)


async def serve(port, origin):
    busy = asyncio.Lock()

    async def handler(ws):
        if busy.locked():
            await ws.close(1013, 'bridge already in use by another page')
            return
        async with busy:
            dongle = Dongle()
            print(f'page connected from {ws.request.headers.get("Origin")}', flush=True)
            try:
                async for raw in ws:
                    req = json.loads(raw)
                    reply = {'id': req['id'], 'ok': True}
                    try:
                        op = req['op']
                        if op == 'info':
                            reply['info'] = await asyncio.to_thread(dongle.info)
                        elif op == 'open':
                            await asyncio.to_thread(dongle.open)
                        elif op == 'close':
                            await asyncio.to_thread(dongle.close)
                        elif op == 'ctrl_out':
                            data = base64.b64decode(req.get('data', ''))
                            reply['n'] = await asyncio.to_thread(
                                dongle.ctrl_out, req['request'], req['value'], req['index'], data)
                        elif op == 'out':
                            reply['n'] = await asyncio.to_thread(dongle.write, req['ep'], base64.b64decode(req['data']))
                        elif op == 'in':
                            data = await asyncio.to_thread(dongle.read, req['ep'], req['length'])
                            reply['data'] = base64.b64encode(data).decode()
                        elif op == 'xfer':
                            # One radio packet: write it, then read the dongle's answer
                            # (status + ACK payload). Half the round trips of out + in.
                            data = await asyncio.to_thread(dongle.xfer, req['ep'], base64.b64decode(req['data']), req['length'])
                            reply['data'] = base64.b64encode(data).decode()
                        else:
                            raise ValueError(f'unknown op {op}')
                    except Exception as e:  # report to the page, keep serving
                        reply = {'id': req.get('id'), 'ok': False, 'error': f'{type(e).__name__}: {e}'}
                        if isinstance(e, PermissionError):
                            print(e, flush=True)
                    await ws.send(json.dumps(reply))
            except websockets.ConnectionClosed:
                pass
            finally:
                await asyncio.to_thread(dongle.close)
                print('page disconnected, dongle released', flush=True)

    async with websockets.serve(handler, '127.0.0.1', port, origins=[origin], max_size=1 << 20):
        print(f'usb_bridge on ws://127.0.0.1:{port} for pages from {origin}', flush=True)
        await asyncio.Future()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', type=int, default=8766)
    ap.add_argument('--origin', default='http://127.0.0.1:8765')
    args = ap.parse_args()
    try:
        asyncio.run(serve(args.port, args.origin))
    except KeyboardInterrupt:
        sys.exit(0)


if __name__ == '__main__':
    main()
