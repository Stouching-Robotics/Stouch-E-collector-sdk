"""Recording queues bounded by both packet count and payload bytes."""
import queue
import time


class BudgetQueue(queue.Queue):
    def __init__(self, maxsize, max_bytes, size_of=lambda item: len(item.payload)):
        super().__init__(maxsize)
        if type(max_bytes) is not int or max_bytes <= 0:
            raise ValueError('max_bytes must be a positive integer')
        self.max_bytes, self.size_of = max_bytes, size_of
        self.bytes = self.peak_bytes = self.peak_items = self.rejected = 0

    def put(self, item, block=True, timeout=None):
        size = self.size_of(item)
        with self.not_full:
            deadline = None if timeout is None else time.monotonic()+timeout
            while self._qsize() >= self.maxsize or self.bytes+size > self.max_bytes:
                if size > self.max_bytes or not block:
                    self.rejected += 1
                    raise queue.Full('recording buffer byte/item budget exceeded')
                left = None if deadline is None else deadline-time.monotonic()
                if left is not None and left <= 0:
                    self.rejected += 1
                    raise queue.Full('recording buffer wait timed out')
                self.not_full.wait(left)
            self._put((item,size))
            self.bytes += size
            self.peak_bytes = max(self.peak_bytes,self.bytes)
            self.peak_items = max(self.peak_items,self._qsize())
            self.unfinished_tasks += 1
            self.not_empty.notify()

    def _get(self):
        item,size = super()._get()
        self.bytes -= size
        return item

    def snapshot(self):
        with self.mutex:
            return {'capacity':self.maxsize,'byte_capacity':self.max_bytes,
                    'items':self._qsize(),'bytes':self.bytes,'peak_items':self.peak_items,
                    'peak_bytes':self.peak_bytes,'rejected':self.rejected}
