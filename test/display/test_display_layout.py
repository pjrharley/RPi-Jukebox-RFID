"""Tests of what the now-playing display shows."""
from components.display import layout
from components.display.layout import PAUSE, PLAY


def test_text_is_folded_to_ascii():
    assert layout.to_display_text('Café Ünïcode ß – “x”…') == 'Cafe Unicode ss - "x"...'
    assert layout.to_display_text('a\\b~c') == 'a/b-c'
    assert layout.to_display_text('多 x') == '? x'
    assert layout.to_display_text(' two\n lines ') == 'two lines'
    assert layout.to_display_text(None) == ''


def test_short_text_is_padded():
    assert layout.scroll('Hi', 5, step=7) == 'Hi   '


def test_long_text_waits_then_scrolls_and_wraps():
    text = 'abcdefgh'
    width = 4
    shown = [layout.scroll(text, width, step) for step in range(layout.SCROLL_HOLD + 13)]
    assert shown[:layout.SCROLL_HOLD + 1] == ['abcd'] * (layout.SCROLL_HOLD + 1)
    assert shown[layout.SCROLL_HOLD + 1] == 'bcde'
    assert 'h   ' in shown
    # One full loop later it is back at the start
    loop = len(text) + len(layout.SCROLL_GAP) + layout.SCROLL_HOLD
    assert layout.scroll(text, width, loop) == 'abcd'
    assert all(len(line) == width for line in shown)


def test_two_rows_show_state_title_and_artist():
    status = {'state': 'play', 'title': 'Song', 'artist': 'Band'}
    assert layout.render(status, 16, 2, step=0) == [PLAY + 'Song'.ljust(15), 'Band'.ljust(16)]


def test_paused_shows_the_pause_symbol():
    status = {'state': 'pause', 'title': 'Song', 'artist': 'Band'}
    assert layout.render(status, 16, 2, step=0)[0][0] == PAUSE


def test_symbol_stays_while_the_title_scrolls():
    status = {'state': 'play', 'title': 'A very long song title indeed', 'artist': 'Band'}
    line = layout.render(status, 16, 2, step=layout.SCROLL_HOLD + 3)[0]
    assert line == PLAY + 'ery long song t'


def test_untagged_local_files_are_named_after_their_file():
    status = {'state': 'play', 'file': 'Songs/Rhymes/01_Baa_Baa.mp3'}
    assert layout.render(status, 16, 2, step=0)[0] == PLAY + '01 Baa Baa'.ljust(15)


def test_stopped_shows_the_idle_text():
    assert layout.render({'state': 'stop', 'title': 'Old'}, 16, 2, 0, idle_text='Phoniebox') == [
        'Phoniebox'.ljust(16), ' ' * 16]
    assert layout.render(None, 8, 2, 0) == [' ' * 8, ' ' * 8]


def test_four_rows_add_album_and_time():
    status = {'state': 'play', 'title': 'Song', 'artist': 'Band', 'album': 'Album',
              'elapsed': '83.2', 'duration': '296.0'}
    assert layout.render(status, 20, 4, step=0) == [
        'Song'.ljust(20), 'Band'.ljust(20), 'Album'.ljust(20), PLAY + ' 1:23 / 4:56'.ljust(19)]


def test_play_time_with_missing_values():
    assert layout.play_time({'elapsed': '5'}) == '0:05'
    assert layout.play_time({'elapsed': 'x', 'duration': '10'}) == ''


def test_bar_fills_by_pixel_columns():
    full = layout.BAR[-1]
    assert layout.bar(0, 4) == '    '
    assert layout.bar(100, 4) == full * 4
    assert layout.bar(50, 4) == full * 2 + '  '
    assert layout.bar(55, 4) == full * 2 + layout.BAR[0] + ' '
    assert layout.bar(150, 4) == full * 4


def test_volume_replaces_the_last_two_rows():
    assert layout.overlay_volume(['a' * 16, 'b' * 16], 16, 65) == ['Volume       65%', layout.bar(65, 16)]
    assert layout.overlay_volume(['a', 'b', 'c', 'd'], 16, 100)[:3] == ['a', 'b', 'Volume      100%']
    assert layout.overlay_volume(['a'], 16, 5) == ['Volume        5%']


def test_muted_shows_an_empty_bar():
    assert layout.overlay_volume(['', ''], 16, 65, mute=True) == ['Muted        65%', ' ' * 16]
