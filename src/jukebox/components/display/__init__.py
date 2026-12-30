"""
Now-playing display on a character LCD

Shows the title and artist of what is playing, from MPD or Spotify, on a character LCD such as
a 16x2 "1602" module with an I²C adapter. Long text scrolls. The backlight goes off after a
while without playback and comes back on when playback starts.

**Features**

- Title with a play/pause symbol and the artist (2 rows), plus album and play time (4 rows)
- Text folded to plain ASCII, which character LCDs can show
- Backlight off after ``backlight_timeout`` seconds without playback
- "Shutting down..." or "Restarting..." for ``goodbye_seconds`` when the Pi powers off or reboots,
  then the display is cleared and its backlight switched off

**Integration**

Add the module to ``modules: named:`` in ``jukebox.yaml`` and configure it under ``display:``::

    modules:
      named:
        display: display
    display:
      enable: true
      type: hd44780_i2c
      i2c_bus: 1
      i2c_address: auto
      cols: 16
      rows: 2

See ``documentation/builders/components/display/character-lcd.md``.
"""

import logging
import subprocess
import threading
import time
from typing import Callable, Optional

import zmq

import jukebox.cfghandler
import jukebox.plugs as plugs
import jukebox.publishing.subscriber

from . import layout

logger = logging.getLogger('jb.display')
cfg = jukebox.cfghandler.get_handler('jukebox')

display: Optional['NowPlayingDisplay'] = None


class NowPlayingDisplay(threading.Thread):
    """Update a display from ``playerstatus`` and scroll long lines.

    :param screen: Object with ``show(lines)``, ``backlight(on)`` and ``close()``, and ``cols``/``rows``
    :param receive: Returns the next ``playerstatus`` payload, or None after ``timeout`` seconds
    """

    def __init__(self, screen, receive: Callable[[float], Optional[dict]], scroll_interval: float = 0.4,
                 backlight_timeout: float = 60, idle_text: str = '', clock: Callable[[], float] = time.monotonic):
        super().__init__(name='Display', daemon=True)
        self.screen = screen
        self.receive = receive
        self.scroll_interval = scroll_interval
        self.backlight_timeout = backlight_timeout
        self.idle_text = idle_text
        self.clock = clock
        self.status: dict = {}
        self._step = 0
        self._last_playing = clock()
        self._track = None
        self._stop = threading.Event()

    def update(self, status: dict):
        """Take a new ``playerstatus``; a new track or state starts its scrolling from the start."""
        track = (status.get('songid') or status.get('file'), status.get('state'))
        if track != self._track:
            self._track = track
            self._step = 0
        self.status = status

    def tick(self):
        """Draw the current status and switch the backlight."""
        now = self.clock()
        if self.status.get('state') == 'play':
            self._last_playing = now
        lit = self.backlight_timeout <= 0 or now - self._last_playing < self.backlight_timeout
        self.screen.backlight(lit)
        self.screen.show(layout.render(self.status, self.screen.cols, self.screen.rows, self._step, self.idle_text))
        self._step += 1

    def run(self):
        logger.debug('Display thread started')
        next_tick = self.clock()
        while not self._stop.is_set():
            try:
                status = self.receive(max(0.0, next_tick - self.clock()))
                if status is not None:
                    self.update(status)
                if self.clock() >= next_tick:
                    self.tick()
                    next_tick = self.clock() + self.scroll_interval
            except Exception as e:
                logger.error(f"Display update failed: {e.__class__.__name__}: {e}")
                self._stop.wait(5)
        logger.debug('Display thread stopped')

    def stop(self):
        self._stop.set()


def system_stopping() -> Optional[str]:
    """Return ``'poweroff'`` or ``'reboot'`` while the Pi shuts down, None otherwise (e.g. a Jukebox restart)."""
    def systemctl(*args):
        return subprocess.run(['systemctl', *args], capture_output=True, text=True, timeout=2, check=False).stdout

    try:
        if systemctl('is-system-running').strip() != 'stopping':
            return None
        return 'reboot' if 'reboot.target' in systemctl('list-jobs', '--no-legend', '--plain') else 'poweroff'
    except (OSError, subprocess.SubprocessError) as e:
        logger.debug(f"Could not query the system state: {e}")
        return None


def say_goodbye(screen, stopping: Optional[str], texts: dict, seconds: float, sleep=time.sleep):
    """Show the text for ``stopping`` (see :func:`system_stopping`) for ``seconds``, then clear the screen."""
    text = texts.get(stopping) if stopping else None
    if text and seconds > 0:
        screen.backlight(True)
        screen.show(layout.render(None, screen.cols, screen.rows, 0, idle_text=text))
        sleep(seconds)
    screen.close()


def _make_receiver():
    """Return a function receiving ``playerstatus`` payloads from the publisher, with a timeout."""
    sub = jukebox.publishing.subscriber.Subscriber('inproc://PublisherToProxy', ['playerstatus'])

    def receive(timeout: float) -> Optional[dict]:
        if not sub.socket.poll(int(timeout * 1000), zmq.POLLIN):
            return None
        topic, payload = sub.receive()
        return payload if topic == 'playerstatus' and isinstance(payload, dict) else None
    return receive


def _make_screen():
    screen_type = cfg.setndefault('display', 'type', value='hd44780_i2c')
    if screen_type != 'hd44780_i2c':
        raise ValueError(f"Unknown display type '{screen_type}' (supported: hd44780_i2c)")
    from .hd44780_i2c import Hd44780I2c
    return Hd44780I2c(bus=int(cfg.setndefault('display', 'i2c_bus', value=1)),
                      address=cfg.setndefault('display', 'i2c_address', value='auto'),
                      cols=int(cfg.setndefault('display', 'cols', value=16)),
                      rows=int(cfg.setndefault('display', 'rows', value=2)))


@plugs.initialize
def initialize():
    global display
    if cfg.setndefault('display', 'enable', value=False) is not True:
        logger.info('Display is disabled')
        return
    screen = _make_screen()
    display = NowPlayingDisplay(
        screen, _make_receiver(),
        scroll_interval=float(cfg.setndefault('display', 'scroll_interval', value=0.4)),
        backlight_timeout=float(cfg.setndefault('display', 'backlight_timeout', value=60)),
        idle_text=str(cfg.setndefault('display', 'idle_text', value='Phoniebox')))
    # Show what is playing right away, rather than at the next status change
    status = plugs.call_ignore_errors('player', 'ctrl', 'playerstatus')
    if isinstance(status, dict):
        display.update(status)
    display.start()


@plugs.atexit
def atexit(signal_id: int, **ignored_kwargs):
    """Clear the display and switch its backlight off: it stays powered while the Pi is halted."""
    if display is None:
        return
    display.stop()
    display.join(timeout=2)
    texts = {'poweroff': cfg.setndefault('display', 'shutdown_text', value='Shutting down...'),
             'reboot': cfg.setndefault('display', 'reboot_text', value='Restarting...')}
    stopping = system_stopping()
    logger.info(f"Closing the display (system {stopping or 'keeps running'})")
    try:
        say_goodbye(display.screen, stopping, texts,
                    float(cfg.setndefault('display', 'goodbye_seconds', value=2)))
    except Exception as e:
        logger.error(f"Display close failed: {e}")
