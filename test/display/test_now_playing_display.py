"""Tests of the display thread's updates and backlight."""
from types import SimpleNamespace
from unittest.mock import patch

import components.display as display_module
from components.display import NowPlayingDisplay, say_goodbye, system_stopping


class FakeScreen:
    cols = 8
    rows = 2

    def __init__(self):
        self.lines = None
        self.lit = None

    def show(self, lines):
        self.lines = lines

    def backlight(self, on):
        self.lit = on

    def close(self):
        pass


class Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


def make_display(timeout=60):
    clock = Clock()
    screen = FakeScreen()
    return NowPlayingDisplay(screen, receive=lambda t: None, backlight_timeout=timeout,
                             idle_text='Idle', clock=clock), screen, clock


def test_shows_the_latest_status():
    display, screen, _ = make_display()
    display.update({'state': 'play', 'title': 'Song', 'artist': 'Band', 'songid': '1'})
    display.tick()
    assert screen.lines[1] == 'Band    '
    assert screen.lit is True


def test_backlight_goes_off_after_the_timeout_without_playback_and_back_on():
    display, screen, clock = make_display(timeout=60)
    display.update({'state': 'play', 'title': 'Song', 'songid': '1'})
    display.tick()
    display.update({'state': 'pause', 'title': 'Song', 'songid': '1'})
    clock.now += 59
    display.tick()
    assert screen.lit is True
    clock.now += 2
    display.tick()
    assert screen.lit is False

    display.update({'state': 'play', 'title': 'Song', 'songid': '1'})
    display.tick()
    assert screen.lit is True


def test_timeout_zero_keeps_the_backlight_on():
    display, screen, clock = make_display(timeout=0)
    clock.now += 3600
    display.tick()
    assert screen.lit is True


def test_a_new_track_scrolls_from_its_start():
    display, screen, _ = make_display()
    display.update({'state': 'play', 'title': 'A long title here', 'songid': '1'})
    for _ in range(20):
        display.tick()
    display.update({'state': 'play', 'title': 'Another long title', 'songid': '2'})
    display.tick()
    assert screen.lines[0][1:] == 'Another'


def test_a_changed_volume_is_shown_for_a_while_and_lights_up():
    display, screen, clock = make_display(timeout=60)
    display.update({'state': 'pause', 'title': 'Song', 'songid': '1'})
    display.update_volume({'volume': 50, 'mute': False})
    clock.now += 100
    display.tick()
    assert 'Song' in screen.lines[0]
    assert screen.lit is False

    display.update_volume({'volume': 55, 'mute': False})
    display.tick()
    assert '55%' in screen.lines[0]
    assert screen.lit is True

    clock.now += 2
    display.tick()
    assert 'Song' in screen.lines[0]
    assert screen.lit is False


def test_the_same_volume_again_is_not_shown():
    display, screen, _ = make_display()
    display.update({'state': 'play', 'title': 'Song', 'songid': '1'})
    display.update_volume({'volume': 50, 'mute': False})
    display.update_volume({'volume': 50, 'mute': False})
    display.tick()
    assert 'Song' in screen.lines[0]


def test_queued_volume_changes_are_drawn_once_without_scrolling():
    display, screen, _ = make_display()
    display.update_volume({'volume': 50, 'mute': False})
    queue = [('volume.level', {'volume': v, 'mute': False}) for v in (55, 60, 65)]
    display.receive = lambda timeout: queue.pop(0) if queue else None
    with patch.object(screen, 'show', wraps=screen.show) as show:
        display._take_messages(0.4)
    assert show.call_count == 1
    assert '65%' in screen.lines[0]
    assert display._step == 0


class ClosingScreen(FakeScreen):
    def __init__(self):
        super().__init__()
        self.events = []

    def show(self, lines):
        self.events.append(('show', lines))

    def close(self):
        self.events.append(('close',))


TEXTS = {'poweroff': 'Bye', 'reboot': 'Back soon'}


def test_shutdown_shows_the_goodbye_text_then_clears():
    screen = ClosingScreen()
    waits = []
    say_goodbye(screen, 'poweroff', TEXTS, 2, sleep=waits.append)
    assert screen.events == [('show', ['Bye     ', '        ']), ('close',)]
    assert waits == [2]


def test_reboot_shows_its_own_text():
    screen = ClosingScreen()
    say_goodbye(screen, 'reboot', TEXTS, 2, sleep=lambda s: None)
    assert screen.events[0] == ('show', ['Back soo', '        '])


def test_a_jukebox_restart_clears_right_away():
    screen = ClosingScreen()
    waits = []
    say_goodbye(screen, None, TEXTS, 2, sleep=waits.append)
    assert screen.events == [('close',)]
    assert waits == []


def test_system_state_comes_from_systemctl():
    def run(outputs):
        def fake(args, **kwargs):
            return SimpleNamespace(stdout=outputs[args[1]])
        with patch.object(display_module.subprocess, 'run', side_effect=fake):
            return system_stopping()

    assert run({'is-system-running': 'running\n'}) is None
    assert run({'is-system-running': 'stopping\n', 'list-jobs': '12 poweroff.target start waiting\n'}) == 'poweroff'
    assert run({'is-system-running': 'stopping\n', 'list-jobs': '12 reboot.target start waiting\n'}) == 'reboot'
