#!/usr/bin/env python3
"""Office flight UI. Navigation stays on the Raspberry Pi; the page can toggle FAST-LIO2."""

from __future__ import annotations

import argparse
import asyncio
import json
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, PlainTextResponse
from fastapi.staticfiles import StaticFiles

STATIC = Path(__file__).resolve().parent / "static"
MAP_HTML = Path(__file__).resolve().parents[1] / "maps" / "office_fastlio.html"

app = FastAPI(title="Office flight viewer")
app.mount("/static", StaticFiles(directory=STATIC), name="static")

SIM_HOST = "127.0.0.1"
SIM_PORT = 8770


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(STATIC / "index.html")


@app.get("/map")
async def map_view():
    if not MAP_HTML.exists():
        return PlainTextResponse("FAST-LIO2 map is not ready yet. Run the office traverse first.", status_code=404)
    return FileResponse(MAP_HTML)


@app.websocket("/ws")
async def ws_bridge(ws: WebSocket) -> None:
    await ws.accept()
    try:
        reader, writer = await asyncio.open_connection(SIM_HOST, SIM_PORT)
    except OSError as exc:
        await ws.send_json({"type": "error", "error": f"office sim unavailable: {exc}"})
        await ws.close()
        return

    async def sim_to_ws() -> None:
        while True:
            line = await reader.readline()
            if not line:
                break
            try:
                payload = json.loads(line.decode("utf-8"))
            except json.JSONDecodeError:
                continue
            await ws.send_json(payload)

    async def ws_to_sim() -> None:
        while True:
            message = await ws.receive_json()
            writer.write((json.dumps(message) + "\n").encode("utf-8"))
            await writer.drain()

    try:
        await asyncio.gather(sim_to_ws(), ws_to_sim())
    except (WebSocketDisconnect, ConnectionError, asyncio.IncompleteReadError):
        pass
    finally:
        writer.close()
        try:
            await writer.wait_closed()
        except Exception:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(description="Office viewer")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--sim-host", default="127.0.0.1")
    parser.add_argument("--sim-port", type=int, default=8770)
    args = parser.parse_args()
    global SIM_HOST, SIM_PORT
    SIM_HOST = args.sim_host
    SIM_PORT = args.sim_port
    import uvicorn

    uvicorn.run(app, host=args.host, port=args.port, log_level="info")


if __name__ == "__main__":
    main()
