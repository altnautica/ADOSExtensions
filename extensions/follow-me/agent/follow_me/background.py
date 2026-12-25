"""Requests the follow loop makes but never waits for.

The pilot takes the vehicle back when no goal reaches it for a second, so the
loop waits on nothing but the goal itself: a detection lease renewed with a
busy vision engine, a config read or a published state must not hold the next
goal up. Each kind of request runs on its own lane, one at a time and in the
order it was posted, so a slow one delays only its own kind.
"""

from __future__ import annotations

import asyncio
from collections import deque
from collections.abc import Awaitable, Callable
from typing import Any

Request = Callable[[], Awaitable[Any]]


class Background:
    """Request lanes. A request that fails is reported to ``on_error`` with
    its lane's name, and the lane goes on with the next."""

    def __init__(self, on_error: Callable[[str, Exception], None]) -> None:
        self._on_error = on_error
        self._waiting: dict[str, deque[tuple[str | None, Request]]] = {}
        self._running: dict[str, asyncio.Task[None]] = {}

    def start(self, lane: str, request: Request) -> bool:
        """Run ``request`` unless the lane is busy; whether it was taken."""
        if lane in self._running:
            return False
        self.post(lane, request)
        return True

    def post(self, lane: str, request: Request, *, replaces: str | None = None) -> None:
        """Run ``request`` after what the lane already holds. With
        ``replaces``, it takes the place of a request posted under the same
        name that has not started yet: only the newest of those counts."""
        waiting = self._waiting.setdefault(lane, deque())
        if replaces is not None:
            stale = next((w for w in waiting if w[0] == replaces), None)
            if stale is not None:
                waiting.remove(stale)
        waiting.append((replaces, request))
        if lane not in self._running:
            self._running[lane] = asyncio.get_running_loop().create_task(self._run(lane))

    async def _run(self, lane: str) -> None:
        waiting = self._waiting[lane]
        try:
            while waiting:
                _name, request = waiting.popleft()
                try:
                    await request()
                except Exception as exc:  # noqa: BLE001 - one request, not the lane
                    self._on_error(lane, exc)
        finally:
            del self._running[lane]

    async def settle(self) -> None:
        """Wait until every lane is empty."""
        while self._running:
            await asyncio.wait(list(self._running.values()))

    async def close(self) -> None:
        """Drop what waits and cut short what runs."""
        for waiting in self._waiting.values():
            waiting.clear()
        running = list(self._running.values())
        for task in running:
            task.cancel()
        await asyncio.gather(*running, return_exceptions=True)


__all__ = ["Background"]
