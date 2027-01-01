"""
What a character display shows, from the shared ``playerstatus``

Pure functions without hardware access, so they can be tested anywhere. Text is folded to
plain ASCII, as character LCDs (HD44780 ROM A00) have no accented or other non-ASCII letters,
and lines longer than the display scroll as a marquee.
"""

import os
import unicodedata
from typing import List, Optional

#: Custom character slots for the state symbols (see :data:`GLYPHS`)
PLAY = '\x00'
PAUSE = '\x01'
STOP = '\x02'
GLYPH_CHARS = (PLAY, PAUSE, STOP)
#: Custom characters of the volume bar, with 1 to 5 of their 5 pixel columns filled from the left
BAR = ('\x03', '\x04', '\x05', '\x06', '\x07')

#: 5x8 bitmaps of the state symbols and the bar, by custom character slot (an HD44780 has 8)
GLYPHS = {
    0: (0b01000, 0b01100, 0b01110, 0b01111, 0b01110, 0b01100, 0b01000, 0b00000),
    1: (0b00000, 0b11011, 0b11011, 0b11011, 0b11011, 0b11011, 0b11011, 0b00000),
    2: (0b00000, 0b11111, 0b11111, 0b11111, 0b11111, 0b11111, 0b00000, 0b00000),
    3: (0b10000,) * 8,
    4: (0b11000,) * 8,
    5: (0b11100,) * 8,
    6: (0b11110,) * 8,
    7: (0b11111,) * 8,
}

_STATE_GLYPH = {'play': PLAY, 'pause': PAUSE}

#: Letters NFKD does not split into a plain letter and an accent
_FOLD = {
    'ß': 'ss', 'æ': 'ae', 'Æ': 'AE', 'ø': 'o', 'Ø': 'O', 'œ': 'oe', 'Œ': 'OE', 'ł': 'l', 'Ł': 'L',
    'đ': 'd', 'Đ': 'D', 'þ': 'th', 'Þ': 'Th',
    '‘': "'", '’': "'", '‚': "'", '“': '"', '”': '"', '„': '"', '–': '-', '—': '-', '…': '...',
    # Not in the HD44780 A00 ROM: it shows a yen sign and an arrow instead
    '\\': '/', '~': '-',
}

#: Spaces between the end of a scrolling text and its start again
SCROLL_GAP = '   '
#: Scroll steps a scrolling text waits at its start
SCROLL_HOLD = 5


def to_display_text(text: Optional[str]) -> str:
    """Fold ``text`` to printable ASCII, on one line."""
    if not text:
        return ''
    folded = []
    for char in unicodedata.normalize('NFKD', str(text)):
        if char in _FOLD:
            folded.append(_FOLD[char])
        elif unicodedata.combining(char):
            continue
        elif char in '\r\n\t':
            folded.append(' ')
        elif ' ' <= char <= '}':
            folded.append(char)
        else:
            folded.append('?')
    return ' '.join(''.join(folded).split())


def scroll(text: str, width: int, step: int) -> str:
    """Return the ``width`` characters of ``text`` shown at scroll ``step``.

    Text that fits is padded. Longer text waits :data:`SCROLL_HOLD` steps at its start, then
    moves one character per step and wraps around after :data:`SCROLL_GAP`.
    """
    if width <= 0:
        return ''
    if len(text) <= width:
        return text.ljust(width)
    loop = text + SCROLL_GAP
    position = step % (len(loop) + SCROLL_HOLD)
    offset = max(0, position - SCROLL_HOLD)
    return (loop + loop)[offset:offset + width]


def track_texts(status: dict) -> dict:
    """Return the display texts of a ``playerstatus``: title, artist, album, state, time."""
    title = status.get('title')
    if not title and status.get('file') and '://' not in str(status.get('file')):
        # Local files without tags are named after their file
        title = os.path.splitext(os.path.basename(str(status['file'])))[0].replace('_', ' ')
    return {
        'title': to_display_text(title),
        'artist': to_display_text(status.get('artist') or status.get('albumartist')),
        'album': to_display_text(status.get('album')),
        'state': status.get('state', 'stop'),
        'time': play_time(status),
    }


def play_time(status: dict) -> str:
    """Return ``m:ss / m:ss`` of the elapsed and total time, or only one of them, or ''."""
    def seconds(key):
        try:
            return float(status[key])
        except (KeyError, TypeError, ValueError):
            return None

    def mmss(value):
        value = int(value)
        return f'{value // 60}:{value % 60:02d}'

    elapsed, duration = seconds('elapsed'), seconds('duration')
    if elapsed is not None and duration:
        return f'{mmss(elapsed)} / {mmss(duration)}'
    if elapsed is not None:
        return mmss(elapsed)
    return ''


def render(status: Optional[dict], cols: int, rows: int, step: int, idle_text: str = '') -> List[str]:
    """Return the ``rows`` lines of ``cols`` characters to show for ``status`` at scroll ``step``.

    2 rows: state symbol and title, artist. 4 rows: title, artist, album, state symbol and time.
    Without a track (stopped), the first line shows ``idle_text``.
    """
    texts = track_texts(status or {})
    if texts['state'] == 'stop' or not (texts['title'] or texts['artist']):
        lines = [to_display_text(idle_text)]
    else:
        glyph = _STATE_GLYPH.get(texts['state'], STOP)
        if rows >= 4:
            lines = [texts['title'], texts['artist'], texts['album'], f"{glyph} {texts['time']}"]
        elif rows == 3:
            lines = [f"{glyph}{texts['title']}", texts['artist'], texts['album']]
        else:
            lines = [f"{glyph}{texts['title']}", texts['artist']]

    shown = []
    for line in (lines + [''] * rows)[:rows]:
        if line[:1] in GLYPH_CHARS:
            # Keep the symbol in place and scroll the rest
            shown.append(line[0] + scroll(line[1:], cols - 1, step))
        else:
            shown.append(scroll(line, cols, step))
    return shown


def bar(percent: float, width: int) -> str:
    """Return a bar of ``width`` characters, filled to ``percent`` in steps of one pixel column."""
    per_char = len(BAR)
    filled = round(max(0, min(100, percent)) * width * per_char / 100)
    full, rest = divmod(filled, per_char)
    return (BAR[-1] * full + (BAR[rest - 1] if rest else '')).ljust(width)


def overlay_volume(lines: List[str], cols: int, volume: int, mute: bool = False) -> List[str]:
    """Return ``lines`` with the last two replaced by the volume and its bar. One row shows only the volume."""
    label = 'Muted' if mute else 'Volume'
    shown = [label + f'{volume}%'.rjust(cols - len(label)), bar(0 if mute else volume, cols)]
    return (lines[:-2] + shown)[:len(lines)]
