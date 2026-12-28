"""Single keys from the operator's terminal (the scene terminal of wamv_arm.launch.py, the rl_policy_node terminal).

The terminal goes to cbreak mode while the reader runs: a key acts without Enter and is not echoed; Ctrl+C still
interrupts. Keys typed with the Korean keyboard layout map to the Latin key at the same place (e.g. ㄱ = r, ㄴ = s), as
in record_toggle.py. Nothing happens when stdin is not a terminal (background runs, pipes, ros2 launch children).
If a crash leaves the terminal without echo: type ``stty sane`` and Enter.
"""

import atexit
import os
import select
import sys
import termios
import threading
import tty

HANGUL = {'ㅂ': 'q', 'ㅃ': 'q', 'ㅈ': 'w', 'ㅉ': 'w', 'ㄷ': 'e', 'ㄸ': 'e', 'ㄱ': 'r', 'ㄲ': 'r', 'ㅅ': 't', 'ㅆ': 't',
          'ㅛ': 'y', 'ㅕ': 'u', 'ㅑ': 'i', 'ㅐ': 'o', 'ㅒ': 'o', 'ㅔ': 'p', 'ㅖ': 'p', 'ㅁ': 'a', 'ㄴ': 's', 'ㅇ': 'd',
          'ㄹ': 'f', 'ㅎ': 'g', 'ㅗ': 'h', 'ㅓ': 'j', 'ㅏ': 'k', 'ㅣ': 'l', 'ㅋ': 'z', 'ㅌ': 'x', 'ㅊ': 'c', 'ㅍ': 'v',
          'ㅠ': 'b', 'ㅜ': 'n', 'ㅡ': 'm'}


def normalise(ch):
    """A typed character -> the lower-case Latin key ('' for other characters)."""
    ch = HANGUL.get(ch, ch).lower()
    return ch if len(ch) == 1 and 'a' <= ch <= 'z' else ('?' if ch == '?' else '')


class KeyReader:
    """Calls ``on_key(key)`` (lower-case Latin letter or '?') from a background thread for every key pressed."""

    def __init__(self, on_key):
        self.on_key = on_key
        self.fd = None
        self.old = None
        self.stop = threading.Event()
        self.thread = None

    def start(self):
        """Returns False (and does nothing) when stdin is not a terminal."""
        if not sys.stdin.isatty():
            return False
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        atexit.register(self.restore)
        self.thread = threading.Thread(target=self._run, name='keys', daemon=True)
        self.thread.start()
        return True

    def _run(self):
        while not self.stop.is_set():
            try:
                ready, _, _ = select.select([self.fd], [], [], 0.2)
                if not ready:
                    continue
                data = os.read(self.fd, 16)
            except (OSError, ValueError):
                return
            if not data:
                return
            for ch in data.decode('utf-8', errors='ignore'):
                key = normalise(ch)
                if key:
                    try:
                        self.on_key(key)
                    except Exception as e:  # noqa: BLE001  (a handler error must not end the reader)
                        print(f'[keys] error in key {key!r}: {e}', flush=True)

    def restore(self):
        self.stop.set()
        if self.fd is not None and self.old is not None:
            try:
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
            except termios.error:
                pass
            self.old = None
