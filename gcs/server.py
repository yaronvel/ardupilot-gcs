#!/usr/bin/env python3
"""Local ground-station web server.

Serves the operator UI and bridges its WebSocket to the drone relay.
Flight decisions stay in the browser. This process only transports JSON.
"""

from __future__ import annotations

import argparse
import asyncio
import json
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

STATIC = Path(__file__).resolve().parent / "static"

app = FastAPI(title="ArduPilot GCS")
app.mount("/static", StaticFiles(directory=STATIC), name="static")

RELAY_HOST = "127.0.0.1"
RELAY_PORT = 8765


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(
        STATIC / "index.html",
        headers={"Cache-Control": "no-store"},
    )


@app.websocket("/ws")
async def ws_bridge(ws: WebSocket) -> None:
    await ws.accept()
    try:
        reader, writer = await asyncio.open_connection(RELAY_HOST, RELAY_PORT)
    except OSError as exc:
        await ws.send_json({"type": "gcs_error", "error": f"relay unavailable: {exc}"})
        await ws.close()
        return

    async def relay_to_ui() -> None:
        while True:
            line = await reader.readline()
            if not line:
                break
            try:
                payload = json.loads(line.decode("utf-8"))
            except json.JSONDecodeError:
                continue
            await ws.send_json(payload)

    async def ui_to_relay() -> None:
        while True:
            payload = await ws.receive_json()
            writer.write((json.dumps(payload) + "\n").encode("utf-8"))
            await writer.drain()

    tasks = [asyncio.create_task(relay_to_ui()), asyncio.create_task(ui_to_relay())]
    try:
        done, pending = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for task in pending:
            task.cancel()
        for task in done:
            exc = task.exception() if not task.cancelled() else None
            if exc and not isinstance(exc, WebSocketDisconnect):
                raise exc
    except WebSocketDisconnect:
        pass
    finally:
        for task in tasks:
            task.cancel()
        writer.close()
        try:
            await writer.wait_closed()
        except Exception:
            pass


def main() -> None:
    parser = argparse.ArgumentParser(description="ArduPilot GCS web server")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--relay-host", default="127.0.0.1")
    parser.add_argument("--relay-port", type=int, default=8765)
    args = parser.parse_args()

    global RELAY_HOST, RELAY_PORT
    RELAY_HOST = args.relay_host
    RELAY_PORT = args.relay_port

    import uvicorn

    uvicorn.run(app, host=args.host, port=args.port, log_level="info")


if __name__ == "__main__":
    main()
