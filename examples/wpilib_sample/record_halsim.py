"""Record the HALSim WebSocket messages a RobotPy program sends.

Acts as the sim-side server (what romi_wpilib_bridge is): accepts the robot
program on ws://0.0.0.0:3300/wpilibws, enables the driver station, feeds a
little encoder data, and writes every message as one JSON line.

    python record_halsim.py out.jsonl [seconds]
"""
import asyncio
import json
import sys

import websockets

out = open(sys.argv[1], "w")
seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 6


async def handler(ws):
    async def feeder():
        await asyncio.sleep(1.5)
        ds = {"type": "DriverStation", "device": "", "data": {">enabled": True, ">autonomous": False, ">new_data": True}}
        await ws.send(json.dumps(ds))
        n = 0
        while True:
            await asyncio.sleep(0.1)
            n += 10
            await ws.send(json.dumps({"type": "Encoder", "device": "0", "data": {">count": n, ">period": 0.01}}))
            await ws.send(json.dumps({"type": "Encoder", "device": "1", "data": {">count": n, ">period": 0.01}}))
            await ws.send(json.dumps({"type": "DIO", "device": "0", "data": {"<>value": False}}))
            await ws.send(json.dumps({"type": "Joystick", "device": "0", "data": {">axes": [0.0, 0.0], ">buttons": [], ">povs": []}}))

    task = asyncio.create_task(feeder())
    try:
        async for msg in ws:
            out.write(json.dumps(json.loads(msg), sort_keys=True) + "\n")
            out.flush()
    finally:
        task.cancel()


async def main():
    async with websockets.serve(handler, "0.0.0.0", 3300):
        await asyncio.sleep(seconds)


asyncio.run(main())
