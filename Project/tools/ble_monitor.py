#!/usr/bin/env python3
"""SynapSense BLE monitor (computer stand-in for the phone app).

Scans for the wearable, subscribes to its notifications and prints them.
Lines typed on stdin are sent as commands (C = cancel, S = status, T = demo, ...).

    pip install bleak
    python tools/ble_monitor.py                 # interactive
    python tools/ble_monitor.py --send T --seconds 60   # scripted demo
    python tools/ble_monitor.py --send T wait:31 C E --seconds 20   # demo + cancel
"""
import argparse
import asyncio
import struct
import sys
import time

from bleak import BleakClient, BleakScanner

NAME = "SynapSense"
NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
EVENT = "7b3a0002-3c2d-4f8e-9a61-5e2b7c9d1a00"
STATUS = "7b3a0003-3c2d-4f8e-9a61-5e2b7c9d1a00"
COMMAND = "7b3a0004-3c2d-4f8e-9a61-5e2b7c9d1a00"
RECORD = "7b3a0005-3c2d-4f8e-9a61-5e2b7c9d1a00"
BATTERY = "00002a19-0000-1000-8000-00805f9b34fb"

EVENTS = {1: "PRE_ALERT", 2: "ALERT", 3: "ESCALATED", 4: "CANCELLED", 5: "EVENT_END",
          6: "POST_EVENT_STILL", 7: "IMPACT_STILL", 8: "LEARN_DONE"}


def stamp():
    return time.strftime("%H:%M:%S")


def on_text(_, data: bytearray):
    print(f"{stamp()}  TEXT   {data.decode(errors='replace')}", flush=True)


def on_event(_, data: bytearray):
    print(f"{stamp()}  EVENT  {data.decode(errors='replace')}", flush=True)


last_live = [""]


def on_live(_, data: bytearray):
    text = data.decode(errors="replace")
    if text.split()[0] != last_live[0].split()[0] if last_live[0] else True:   # print state changes only
        print(f"{stamp()}  LIVE   {text}", flush=True)
    last_live[0] = text


def on_alert(_, data: bytearray):
    if len(data) != 20:
        return
    (typ, state, ev, up, onset, dur, conf, f10, acc, bat, flags) = struct.unpack("<BBHIIHBBHBB", data)
    name = EVENTS.get(typ, f"FAULT {typ & 0x7F}" if typ & 0x80 else str(typ))
    print(f"{stamp()}  RECORD {name} event={ev} onset={onset}s dur={dur}s conf={conf}% "
          f"f={f10 / 10:.1f}Hz acc={acc}mg bat={bat}% flags={flags:#04x}", flush=True)


def on_battery(_, data: bytearray):
    print(f"{stamp()}  BATT   {data[0]}%", flush=True)


async def main(args):
    print("Scanning for", NAME, "...")
    dev = await BleakScanner.find_device_by_name(NAME, timeout=20)
    if dev is None:
        sys.exit("SynapSense not found")
    async with BleakClient(dev) as client:
        print("Connected to", dev.address)
        await client.start_notify(NUS_TX, on_text)
        await client.start_notify(EVENT, on_event)
        await client.start_notify(STATUS, on_live)
        await client.start_notify(RECORD, on_alert)
        await client.start_notify(BATTERY, on_battery)
        print("Status:", (await client.read_gatt_char(STATUS)).decode(errors="replace"))
        for cmd in args.send:
            if cmd.startswith("wait:"):          # e.g. wait:30 pauses 30 s
                await asyncio.sleep(float(cmd[5:]))
                continue
            await asyncio.sleep(1)
            print(f"{stamp()}  SEND   {cmd}")
            await client.write_gatt_char(COMMAND, cmd.encode(), response=True)
        if args.seconds:
            await asyncio.sleep(args.seconds)
            return
        loop = asyncio.get_running_loop()
        while True:
            line = await loop.run_in_executor(None, sys.stdin.readline)
            if not line:
                break
            await client.write_gatt_char(NUS_RX, line.strip().encode(), response=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--send", nargs="*", default=[], help="commands to send after connecting")
    p.add_argument("--seconds", type=float, default=0, help="exit after this many seconds")
    asyncio.run(main(p.parse_args()))
