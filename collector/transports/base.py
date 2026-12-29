"""Byte transports. A transport moves bytes; it knows nothing about frames."""
from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any


class Transport(ABC):
    @abstractmethod
    def open(self) -> dict[str, Any]: ...

    @abstractmethod
    def read(self, max_bytes: int, timeout: float) -> bytes:
        """Return up to max_bytes; b"" when nothing arrived within timeout."""

    @abstractmethod
    def write(self, data: bytes) -> None: ...

    @abstractmethod
    def reset_input(self) -> None:
        """Discard bytes received but not yet read."""

    @abstractmethod
    def close(self) -> None: ...
