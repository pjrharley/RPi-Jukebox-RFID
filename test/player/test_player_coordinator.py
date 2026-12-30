import logging
from types import SimpleNamespace
from unittest.mock import Mock, call, sentinel

import pytest

from components.player.backends.mpd import PlayerMPD
from components.player.coordinator import PlayerCoordinator
from components.player.playcontentcallback import PlayCardState, PlayContentCallbacks
from components.rpc_command_alias import cmd_alias_definitions


def backend_with(**methods):
    defaults = {
        'stop': Mock(),
        'exit': Mock(),
    }
    defaults.update(methods)
    return SimpleNamespace(**defaults)


def test_registers_and_selects_first_backend():
    coordinator = PlayerCoordinator()
    mpd_backend = backend_with()
    other_backend = backend_with()

    coordinator.register_backend('mpd', mpd_backend)
    coordinator.register_backend('other', other_backend)

    assert coordinator.list_backends() == ['mpd', 'other']
    assert coordinator.get_active_backend() == 'mpd'
    assert coordinator.get_default_backend() == 'mpd'
    mpd_backend.stop.assert_not_called()


def test_rejects_invalid_backend_registrations():
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', backend_with())

    with pytest.raises(ValueError, match="must not be empty"):
        coordinator.register_backend('', backend_with())
    with pytest.raises(ValueError, match="already registered"):
        coordinator.register_backend('mpd', backend_with())


@pytest.mark.parametrize(
    ('coordinator_method', 'call_args', 'backend_args'),
    [
        ('get_player_type_and_version', (), ()),
        ('update', (), ()),
        ('update_wait', (), ()),
        ('play', (), ()),
        ('stop', (), ()),
        ('pause', (), (1,)),
        ('pause', (0,), (0,)),
        ('prev', (), ()),
        ('next', (), ()),
        ('seek', (23,), (23,)),
        ('seek_relative', (-10,), (-10,)),
        ('rewind', (), ()),
        ('replay', (), ()),
        ('toggle', (), ()),
        ('replay_if_stopped', (), ()),
        ('shuffle', (), ('toggle',)),
        ('shuffle', ('enable',), ('enable',)),
        ('repeat', (), ('toggle',)),
        ('repeat', ('disable',), ('disable',)),
        ('get_current_song', ('title',), ('title',)),
        ('map_filename_to_playlist_pos', ('song.mp3',), ('song.mp3',)),
        ('remove', (), ()),
        ('move', (), ()),
        ('play_single', ('album/song.mp3',), ('album/song.mp3',)),
        ('resume', (), ()),
        ('get_single_coverart', ('album/song.mp3',), ('album/song.mp3',)),
        ('get_album_coverart', ('Artist', 'Album'), ('Artist', 'Album')),
        ('flush_coverart_cache', (), ()),
        ('get_folder_content', ('album',), ('album',)),
        ('play_folder', ('album',), ('album', False)),
        ('play_folder', ('album', True), ('album', True)),
        ('play_album', ('Artist', 'Album'), ('Artist', 'Album')),
        ('queue_load', ('album',), ('album',)),
        ('playerstatus', (), ()),
        ('playlistinfo', (), ()),
        ('list_all_dirs', (), ()),
        ('list_albums', (), ()),
        ('list_songs_by_artist_and_album', ('Artist', 'Album'), ('Artist', 'Album')),
        ('get_song_by_url', ('album/song.mp3',), ('album/song.mp3',)),
        ('get_volume', (), ()),
        ('set_volume', (42,), (42,)),
    ],
)
def test_delegates_existing_player_contract(
        coordinator_method, call_args, backend_args):
    backend_method = Mock(return_value=sentinel.result)
    backend = backend_with(**{coordinator_method: backend_method})
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', backend)

    result = getattr(coordinator, coordinator_method)(*call_args)

    assert result is sentinel.result
    backend_method.assert_called_once_with(*backend_args)


@pytest.mark.parametrize(
    ('status', 'expected'),
    [
        ({'state': 'play', 'elapsed': '42.500'}, 'seek'),
        ({'state': 'pause', 'elapsed': '3.100'}, 'seek'),
        ({'state': 'play', 'elapsed': '3.000'}, 'prev'),
        ({'state': 'play'}, 'prev'),
        ({'state': 'stop', 'elapsed': '42.500'}, 'prev'),
        (None, 'prev'),
    ],
)
def test_prev_or_restart_restarts_song_after_threshold(status, expected):
    backend = backend_with(playerstatus=Mock(return_value=status), seek=Mock(), prev=Mock())
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', backend)

    coordinator.prev_or_restart()

    if expected == 'seek':
        backend.seek.assert_called_once_with(0)
        backend.prev.assert_not_called()
    else:
        backend.prev.assert_called_once_with()
        backend.seek.assert_not_called()


def test_prev_or_restart_threshold_is_configurable():
    backend = backend_with(playerstatus=Mock(return_value={'state': 'play', 'elapsed': '8'}), seek=Mock(), prev=Mock())
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', backend)

    coordinator.prev_or_restart(threshold=10)

    backend.prev.assert_called_once_with()


def test_switch_stops_old_backend_before_new_content_starts():
    events = []
    mpd_backend = backend_with(stop=Mock(side_effect=lambda: events.append('mpd.stop')))
    streaming_backend = backend_with(
        play_single=Mock(side_effect=lambda content: events.append(f'play:{content}'))
    )
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', mpd_backend)
    coordinator.register_backend('streaming', streaming_backend)

    coordinator.play_single('service:track:123', provider='streaming')

    assert events == ['mpd.stop', 'play:service:track:123']
    assert coordinator.get_active_backend() == 'streaming'


def test_switch_updates_optional_backend_activation_state():
    local_backend = backend_with(set_active=Mock())
    streaming_backend = backend_with(set_active=Mock())
    coordinator = PlayerCoordinator()

    coordinator.register_backend('local', local_backend)
    coordinator.register_backend('streaming', streaming_backend)
    coordinator.select_backend('streaming')

    local_backend.set_active.assert_has_calls([call(True), call(False)])
    streaming_backend.set_active.assert_called_once_with(True)


def test_provider_qualified_content_selects_matching_backend():
    events = []
    local_backend = backend_with(
        stop=Mock(side_effect=lambda: events.append('local.stop')),
    )
    streaming_backend = backend_with(
        play_album=Mock(
            side_effect=lambda artist, album, uri: events.append(f'play:{uri}')
        ),
    )
    coordinator = PlayerCoordinator()
    coordinator.register_backend('local', local_backend)
    coordinator.register_backend('streaming', streaming_backend)

    coordinator.play_album(
        'Artist',
        'Album',
        content_uri='service:album:123',
        provider='streaming',
    )

    assert events == ['local.stop', 'play:service:album:123']
    assert coordinator.get_active_backend() == 'streaming'


def test_unqualified_content_switches_back_to_default_backend():
    local_backend = backend_with(play_single=Mock())
    streaming_backend = backend_with()
    coordinator = PlayerCoordinator()
    coordinator.register_backend('local', local_backend)
    coordinator.register_backend('streaming', streaming_backend)
    coordinator.select_backend('streaming')

    coordinator.play_single('Stories/Chapter 1: Arrival.mp3')

    streaming_backend.stop.assert_called_once_with()
    local_backend.play_single.assert_called_once_with(
        'Stories/Chapter 1: Arrival.mp3'
    )
    assert coordinator.get_active_backend() == 'local'


def test_selecting_active_backend_does_not_stop_it():
    backend = backend_with()
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', backend)

    assert coordinator.select_backend('mpd') == 'mpd'

    backend.stop.assert_not_called()


def test_unknown_backend_and_unsupported_operation_errors_are_clear():
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', backend_with())

    with pytest.raises(KeyError, match="Unknown player backend 'missing'"):
        coordinator.select_backend('missing')
    with pytest.raises(NotImplementedError, match="does not support 'play'"):
        coordinator.play()


def test_plain_folder_content_routes_to_mpd_backend():
    play_folder = Mock(return_value=sentinel.playback)
    coordinator = PlayerCoordinator()
    coordinator.register_backend('mpd', backend_with(play_folder=play_folder))

    result = coordinator.play_folder('stories/chapter-one')

    assert result is sentinel.playback
    play_folder.assert_called_once_with('stories/chapter-one', False)


def test_folder_content_switches_back_to_default_backend():
    local_backend = backend_with(play_folder=Mock())
    streaming_backend = backend_with()
    coordinator = PlayerCoordinator()
    coordinator.register_backend('local', local_backend)
    coordinator.register_backend('streaming', streaming_backend)
    coordinator.select_backend('streaming')

    coordinator.play_folder('stories')

    streaming_backend.stop.assert_called_once_with()
    local_backend.play_folder.assert_called_once_with('stories', False)
    assert coordinator.get_active_backend() == 'local'


@pytest.mark.parametrize(
    ('is_second_swipe', 'expected_state', 'expected_action'),
    [
        (False, PlayCardState.firstSwipe, 'play_folder'),
        (True, PlayCardState.secondSwipe, 'second_swipe'),
    ],
)
def test_play_card_callbacks_run_before_backend_action(
        is_second_swipe, expected_state, expected_action):
    events = []
    callbacks = PlayContentCallbacks('test_callbacks', logging.getLogger(__name__))
    callbacks.register(
        lambda content, state: events.append(call('callback', content, state))
    )
    backend = backend_with(
        is_second_swipe=Mock(return_value=is_second_swipe),
        play_folder=Mock(
            side_effect=lambda content, recursive: events.append(call('play_folder'))
        ),
        play_second_swipe=Mock(
            side_effect=lambda: events.append(call('second_swipe'))
        ),
    )
    coordinator = PlayerCoordinator(callbacks)
    coordinator.register_backend('mpd', backend)

    coordinator.play_card('stories', recursive=True)

    assert events == [
        call('callback', 'stories', expected_state),
        call(expected_action),
    ]
    backend.is_second_swipe.assert_called_once_with('stories')
    if is_second_swipe:
        backend.play_folder.assert_not_called()
        backend.play_second_swipe.assert_called_once_with()
    else:
        backend.play_folder.assert_called_once_with('stories', True)
        backend.play_second_swipe.assert_not_called()


def test_play_card_preserves_empty_mpd_return_value():
    backend = PlayerMPD.__new__(PlayerMPD)
    backend.second_swipe_action = Mock(return_value=sentinel.result)

    assert backend.play_second_swipe() is None
    backend.second_swipe_action.assert_called_once_with()


def test_playerstatus_is_returned_without_translation():
    player_status = {
        'state': 'play',
        'songid': '4',
        'title': 'Story',
        'artist': 'Reader',
        'album': 'Collection',
        'file': 'stories/story.mp3',
        'elapsed': '12.5',
        'duration': '60.0',
        'random': '0',
        'repeat': '0',
        'single': '0',
    }
    coordinator = PlayerCoordinator()
    coordinator.register_backend(
        'mpd', backend_with(playerstatus=Mock(return_value=player_status))
    )

    assert coordinator.playerstatus() is player_status


def test_library_sources_and_items_are_provider_aware():
    local = backend_with(
        library_source=Mock(return_value={
            'id': 'local',
            'label': 'Local',
            'views': [],
        }),
        list_library_items=Mock(return_value=[{'provider': 'local'}]),
    )
    streaming = backend_with(
        library_source=Mock(return_value={
            'id': 'streaming',
            'label': 'Streaming',
            'views': [],
        }),
        list_library_items=Mock(return_value=[{'provider': 'streaming'}]),
    )
    coordinator = PlayerCoordinator()
    coordinator.register_backend('local', local)
    coordinator.register_backend('streaming', streaming)

    assert [source['id'] for source in coordinator.list_library_sources()] == [
        'local',
        'streaming',
    ]
    assert coordinator.list_library_items(content_types=['album']) == [
        {'provider': 'local'},
        {'provider': 'streaming'},
    ]
    assert coordinator.list_library_items(
        provider='streaming',
        content_types=['playlist'],
    ) == [{'provider': 'streaming'}]
    local.list_library_items.assert_called_once_with(['album'])
    streaming.list_library_items.assert_has_calls([
        call(['album']),
        call(['playlist']),
    ])


def test_library_songs_route_to_the_provider():
    local = backend_with()
    streaming = backend_with(list_library_songs=Mock(return_value=[{'file': 'streaming:track:T'}]))
    coordinator = PlayerCoordinator()
    coordinator.register_backend('local', local)
    coordinator.register_backend('streaming', streaming)

    assert coordinator.list_library_songs(provider='streaming') == [{'file': 'streaming:track:T'}]


def test_combined_catalog_ignores_unavailable_optional_backend():
    local = backend_with(
        list_library_items=Mock(return_value=[{'provider': 'local'}]),
    )
    unavailable = backend_with(
        list_library_items=Mock(side_effect=RuntimeError('offline')),
    )
    coordinator = PlayerCoordinator()
    coordinator.register_backend('local', local)
    coordinator.register_backend('unavailable', unavailable)

    assert coordinator.list_library_items() == [{'provider': 'local'}]

    with pytest.raises(RuntimeError, match='offline'):
        coordinator.list_library_items(provider='unavailable')


def test_existing_rpc_aliases_still_target_player_ctrl():
    expected_methods = {
        'play_card': 'play_card',
        # Cards resume their content when swiped again
        'play_album': 'play_album_card',
        'play_single': 'play_single_card',
        'play_folder': 'play_folder_card',
        'play': 'play',
        'pause': 'pause',
        'next_song': 'next',
        'prev_song': 'prev',
        'toggle': 'toggle',
        'shuffle': 'shuffle',
        'repeat': 'repeat',
        'flush_coverart_cache': 'flush_coverart_cache',
    }

    for alias, method in expected_methods.items():
        definition = cmd_alias_definitions[alias]
        assert definition['package'] == 'player'
        assert definition['plugin'] == 'ctrl'
        assert definition['method'] == method


def test_exit_closes_all_backends_in_reverse_registration_order():
    first = backend_with(exit=Mock(return_value=sentinel.first))
    second = backend_with(exit=Mock(return_value=sentinel.second))
    coordinator = PlayerCoordinator()
    coordinator.register_backend('first', first)
    coordinator.register_backend('second', second)

    assert coordinator.exit() == [sentinel.second, sentinel.first]


def card_backends(second_swipe=True):
    mpd = backend_with(play_album=Mock(), play_single=Mock(), play_folder=Mock(), is_second_swipe=Mock(return_value=False))
    spotify = backend_with(play_album=Mock(), play_single=Mock(), set_active=Mock(),
                           is_second_swipe_of=Mock(return_value=second_swipe), play_second_swipe=Mock())
    callbacks = Mock()
    coordinator = PlayerCoordinator(play_card_callbacks=callbacks)
    coordinator.register_backend('mpd', mpd)
    coordinator.register_backend('spotify', spotify)
    return coordinator, mpd, spotify, callbacks


def test_swiping_the_same_card_again_runs_the_second_swipe_action():
    coordinator, _, spotify, callbacks = card_backends()

    coordinator.play_album_card('Band', 'Album', 'spotify:album:A', 'spotify')
    coordinator.play_album_card('Band', 'Album', 'spotify:album:A', 'spotify')

    spotify.play_album.assert_called_once_with('Band', 'Album', 'spotify:album:A')
    spotify.is_second_swipe_of.assert_called_once_with('spotify:album:A')
    spotify.play_second_swipe.assert_called_once_with()
    # Play card callbacks (e.g. folder synchronisation) are for folders only
    callbacks.run_callbacks.assert_not_called()


def test_another_card_in_between_starts_the_content_over():
    coordinator, mpd, spotify, _ = card_backends()

    coordinator.play_album_card('Band', 'Album', 'spotify:album:A', 'spotify')
    coordinator.play_single_card('spotify:track:T', 'spotify')
    coordinator.play_card('folder')
    coordinator.play_album_card('Band', 'Album', 'spotify:album:A', 'spotify')

    assert spotify.play_album.call_count == 2
    spotify.play_second_swipe.assert_not_called()


def test_content_no_longer_loaded_starts_over():
    # e.g. something else was started from a phone with Spotify Connect
    coordinator, _, spotify, _ = card_backends(second_swipe=False)

    coordinator.play_single_card('spotify:track:T', 'spotify')
    coordinator.play_single_card('spotify:track:T', 'spotify')

    assert spotify.play_single.call_count == 2
    spotify.play_second_swipe.assert_not_called()


def test_local_cards_pass_their_content_to_the_second_swipe_check():
    coordinator, mpd, _, callbacks = card_backends()
    mpd.is_second_swipe_of = Mock(return_value=True)
    mpd.play_second_swipe = Mock()

    coordinator.play_album_card('Band', 'Album')
    coordinator.play_album_card('Band', 'Album')
    coordinator.play_folder_card('Songs/Rhymes')
    coordinator.play_folder_card('Songs/Rhymes')
    coordinator.play_single_card('song.mp3')
    coordinator.play_single_card('song.mp3')

    assert [c.args for c in mpd.is_second_swipe_of.call_args_list] == [
        (('album', 'Band', 'Album'),), (('folder', 'Songs/Rhymes'),), ('song.mp3',)]
    assert mpd.play_second_swipe.call_count == 3
    mpd.play_album.assert_called_once_with('Band', 'Album')
    mpd.play_folder.assert_called_once_with('Songs/Rhymes', False)
    assert [c.args for c in callbacks.run_callbacks.call_args_list] == [
        ('Songs/Rhymes', PlayCardState.firstSwipe),
        ('Songs/Rhymes', PlayCardState.secondSwipe),
    ]


def test_backends_without_second_swipe_always_play_cards():
    coordinator, mpd, _, _ = card_backends()

    coordinator.play_album_card('Band', 'Album')
    coordinator.play_album_card('Band', 'Album')
    coordinator.play_single_card('song.mp3')
    coordinator.play_single_card('song.mp3')

    assert mpd.play_album.call_count == 2
    assert mpd.play_single.call_count == 2
    mpd.is_second_swipe.assert_not_called()


def test_web_app_play_never_counts_as_second_swipe():
    coordinator, _, spotify, _ = card_backends()

    coordinator.play_album('Band', 'Album', 'spotify:album:A', 'spotify')
    coordinator.play_album('Band', 'Album', 'spotify:album:A', 'spotify')

    assert spotify.play_album.call_count == 2
    spotify.is_second_swipe_of.assert_not_called()
