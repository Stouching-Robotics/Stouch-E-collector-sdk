"""Independent FIFO lanes with ONE bounded budget, including in-flight jobs."""
from collections import deque
import queue
import threading
import time


class LaneQueue:
    def __init__(self, capacity, max_bytes, size_of):
        self.capacity, self.max_bytes, self.size_of = capacity, max_bytes, size_of
        self._lock = threading.Lock()
        self._lanes = {}
        self._closed = False
        self._items = self._bytes = self._peak_items = self._peak_bytes = self._rejected = 0
        self._held_items = self._held_bytes = self._peak_held_items = self._peak_held_bytes = 0

    def hold_nowait(self, size):
        with self._lock:
            if self._items + self._held_items >= self.capacity or self._bytes + self._held_bytes + size > self.max_bytes:
                self._rejected += 1
                raise queue.Full("reference buffer byte/item budget exceeded")
            self._held_items += 1
            self._held_bytes += size
            self._peak_held_items = max(self._peak_held_items, self._held_items)
            self._peak_held_bytes = max(self._peak_held_bytes, self._held_bytes)
            self._peak_items = max(self._peak_items, self._items + self._held_items)
            self._peak_bytes = max(self._peak_bytes, self._bytes + self._held_bytes)

    def release_hold(self, size):
        with self._lock:
            self._held_items = max(0, self._held_items - 1)
            self._held_bytes = max(0, self._held_bytes - size)

    def register(self, key):
        with self._lock:
            self._lanes.setdefault(key, {
                "queue": deque(), "condition": threading.Condition(self._lock),
                "queued_bytes": 0, "in_flight": 0, "submitted": 0, "completed": 0,
                "coalesced": 0, "open_batch": None,
                "rejected": 0, "discarded": 0, "peak_items": 0, "peak_bytes": 0,
                "processing_ms": 0.0, "max_processing_ms": 0.0,
                "current": None, "current_since": None, "last_error": None})

    def put_nowait(self, key, item, *, coalesce=False, max_batch_bytes=65536):
        size = self.size_of(item)
        with self._lock:
            lane = self._lanes[key]
            if self._closed or lane["last_error"]:
                raise RuntimeError(f"reference lane is closed: {key}")
            if self._bytes + self._held_bytes + size > self.max_bytes:
                self._rejected += 1
                lane["rejected"] += 1
                raise queue.Full("reference buffer byte/item budget exceeded")
            if coalesce:
                open_entry = lane["open_batch"]
                if open_entry is not None and open_entry[1] + size <= max_batch_bytes:
                    open_entry[0][2].extend(item[2])
                    open_entry[1] += size
                    lane["queued_bytes"] += size
                    lane["coalesced"] += 1
                    lane["peak_bytes"] = max(lane["peak_bytes"], lane["queued_bytes"])
                    self._bytes += size
                    self._peak_bytes = max(self._peak_bytes, self._bytes + self._held_bytes)
                    return
            if self._items + self._held_items >= self.capacity:
                self._rejected += 1
                lane["rejected"] += 1
                raise queue.Full("reference buffer byte/item budget exceeded")
            entry = [item, size]
            lane["queue"].append(entry)
            if coalesce:
                lane["open_batch"] = entry
            lane["queued_bytes"] += size
            lane["submitted"] += 1
            lane["peak_items"] = max(lane["peak_items"], len(lane["queue"]))
            lane["peak_bytes"] = max(lane["peak_bytes"], lane["queued_bytes"])
            self._items += 1
            self._bytes += size
            self._peak_items = max(self._peak_items, self._items + self._held_items)
            self._peak_bytes = max(self._peak_bytes, self._bytes + self._held_bytes)
            lane["condition"].notify()

    def get(self, key):
        with self._lock:
            lane = self._lanes[key]
            while not lane["queue"]:
                if self._closed or lane["last_error"]:
                    raise EOFError(key)
                lane["condition"].wait()
            entry = lane["queue"].popleft()
            if lane["open_batch"] is entry:
                lane["open_batch"] = None
            item, size = entry[0], entry[1]
            lane["queued_bytes"] -= size
            lane["in_flight"] += 1
            payload = item[2]
            lane["current"] = {"stream": item[1], "seq": getattr(payload, "seq", None)}
            lane["current_since"] = time.monotonic()
            return item, size

    def task_done(self, key, size, error=None):
        with self._lock:
            lane = self._lanes[key]
            elapsed = (time.monotonic() - lane["current_since"]) * 1000
            lane["processing_ms"] += elapsed
            lane["max_processing_ms"] = max(lane["max_processing_ms"], elapsed)
            lane["current"] = lane["current_since"] = None
            lane["in_flight"] -= 1
            self._items -= 1
            self._bytes -= size
            if error is None:
                lane["completed"] += 1
            else:
                lane["last_error"] = str(error)
                lane["open_batch"] = None
                for entry in lane["queue"]:
                    self._items -= 1
                    self._bytes -= entry[1]
                    lane["discarded"] += 1
                lane["queue"].clear()
                lane["queued_bytes"] = 0

    def close(self):
        with self._lock:
            self._closed = True
            for lane in self._lanes.values():
                lane["condition"].notify_all()

    def snapshot(self):
        with self._lock:
            now = time.monotonic()
            lanes = {}
            for key, lane in self._lanes.items():
                lanes[key] = {field: lane[field] for field in (
                    "submitted", "completed", "coalesced", "rejected", "discarded", "in_flight",
                    "peak_items", "peak_bytes", "max_processing_ms", "last_error")}
                lanes[key].update(items=len(lane["queue"]), bytes=lane["queued_bytes"],
                    current=lane["current"],
                    current_processing_ms=(now-lane["current_since"])*1000 if lane["current_since"] else 0,
                    mean_processing_ms=lane["processing_ms"]/max(1,lane["completed"]))
            return {"capacity": self.capacity, "byte_capacity": self.max_bytes,
                    "items": self._items + self._held_items, "bytes": self._bytes + self._held_bytes,
                    "alignment_held_items": self._held_items, "alignment_held_bytes": self._held_bytes,
                    "peak_held_items": self._peak_held_items, "peak_held_bytes": self._peak_held_bytes,
                    "peak_items": self._peak_items, "peak_bytes": self._peak_bytes,
                    "rejected": self._rejected, "includes_in_flight": True, "lanes": lanes}
