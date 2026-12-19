"""Local MC process requests. The launch supervisor owns the command and lifecycle."""

import asyncio
import json
import os
import stat
import re
from contextlib import suppress

from fastapi import APIRouter, Depends, HTTPException, Request, Response


async def exchange(path: str, command: bytes) -> dict:
    reader, writer = await asyncio.open_unix_connection(path, limit=8192)
    try:
        writer.write(command)
        await writer.drain()
        data = json.loads(await reader.readline())
        if not isinstance(data, dict) or data.get("state") not in (
            "stopped", "starting", "running", "error"
        ):
            raise ValueError("Invalid MC reply")
        return {"state": data["state"], "message": str(data.get("message", ""))}
    finally:
        writer.close()
        with suppress(OSError):
            await writer.wait_closed()


def local_request(request: Request, response: Response):
    host = request.headers.get("host", "")
    origin = request.headers.get("origin")
    start = request.method == "POST"
    if (
        not request.client
        or request.client.host not in ("127.0.0.1", "::1")
        or not re.fullmatch(r"(127\.0\.0\.1|localhost|\[::1\])(:[0-9]+)?", host)
        or ((start or origin is not None) and origin != f"{request.url.scheme}://{host}")
        or request.headers.get("sec-fetch-site", "same-origin") != "same-origin"
        or (start and request.headers.get("x-anakin-mc") != "start")
    ):
        raise HTTPException(403, "Local same-origin requests only")
    if request.url.query or request.headers.get("content-length", "0") != "0" or "transfer-encoding" in request.headers:
        raise HTTPException(400, "No arguments accepted")
    response.headers["Cache-Control"] = "no-store"


def tail(path: str) -> dict:
    # Fixed launcher-owned file. Never accept a path or seek offset from HTTP.
    limit = 65536
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        with os.fdopen(fd, "rb") as file:
            info = os.fstat(fd)
            if not stat.S_ISREG(info.st_mode):
                raise HTTPException(503, "Invalid MC log")
            offset = max(0, info.st_size - limit)
            file.seek(offset)
            data = file.read(limit)
    except FileNotFoundError:
        return {"lines": [], "truncated": False}
    except OSError as exc:
        raise HTTPException(503, "MC log unavailable") from exc
    text = re.sub(r"\x1b\[[0-9;]*m", "", data.decode("utf-8", errors="replace"))
    lines = text.splitlines()
    return {"lines": lines[-300:], "truncated": bool(offset or len(lines) > 300)}


def mc_router(path: str | None, log: str | None) -> APIRouter:
    router = APIRouter(dependencies=[Depends(local_request)])

    if log:
        @router.get("/api/mc/logs")
        def logs():
            return tail(log)

    if not path:
        return router

    @router.api_route("/api/mc", methods=["GET", "POST"])
    async def mc(request: Request):
        start = request.method == "POST"
        try:
            return await asyncio.wait_for(exchange(path, b"start\n" if start else b"status\n"), 5)
        except (OSError, ValueError, asyncio.TimeoutError) as exc:
            raise HTTPException(503, "MC supervisor unavailable") from exc

    return router
