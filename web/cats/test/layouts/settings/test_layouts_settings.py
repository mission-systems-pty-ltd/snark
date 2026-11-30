'''settings of feeds saved in layouts'''

from common_layouts import *

@pytest.mark.parametrize( 'change, expected', [
    ( ( 'view', 'compact' ), [ 'compact', True, 50 ] ),
    ( ( 'view', 'hide' ), [ 'hide', False, 50 ] ),
    ( ( 'auto refresh', False ), [ 'show', False, 50 ] ),
    ( ( 'refresh interval', '40' ), [ 'show', True, 40 ] ) ] )
def test_settings_are_saved( browser, backend, show, change, expected ):
    show( feeds )
    ready( browser, feeds )
    assert not shown( browser, 'save' )
    setting( browser, 'a', *change )
    assert shown( browser, 'save' )
    press( browser, 'save' )
    assert not shown( browser, 'save' )
    show( feeds )
    assert settings_of( browser, 'a' ) == expected
    assert settings_of( browser, 'b' ) == [ 'show', True, 50 ]
    assert not shown( browser, 'save' )
    assert list( stored( browser )['layouts'][0]['state']['settings'] ) == [ 'a' ] # only what the user has changed

def test_settings_put_back_are_not_stored( browser, backend, show ):
    show( feeds )
    setting( browser, 'a', 'refresh interval', '40' )
    press( browser, 'save' )
    setting( browser, 'a', 'refresh interval', '50' )
    press( browser, 'save' )
    assert stored( browser )['layouts'][0]['state']['settings'] == {}

def test_other_settings_are_not_saved( browser, backend, show ):
    show( feeds )
    setting( browser, 'a', 'feed alert', False )
    setting( browser, 'a', 'show items', '5' )
    assert not shown( browser, 'save' )

def test_frontend_json_wins( browser, backend, show ): # for the setting that has changed there, not for the rest
    show( feeds )
    setting( browser, 'a', 'refresh interval', '40' )
    setting( browser, 'a', 'view', 'compact' )
    press( browser, 'save' )
    changed = { **feeds, 'a': text( refresh={ 'auto': True, 'interval': 30 } ) }
    show( changed )
    assert settings_of( browser, 'a' ) == [ 'compact', True, 30 ]
    assert not shown( browser, 'save' ) # nothing changed by user
    setting( browser, 'b', 'view', 'compact' )
    press( browser, 'save' )
    show( feeds ) # saved value is gone for good
    assert settings_of( browser, 'a' ) == [ 'compact', True, 50 ]

def test_frontend_json_auto_wins( browser, backend, show ):
    show( feeds )
    setting( browser, 'a', 'auto refresh', False )
    press( browser, 'save' )
    changed = { **feeds, 'a': text( refresh={ 'auto': False, 'interval': 50 } ) }
    show( changed )
    show( feeds )
    assert settings_of( browser, 'a' ) == [ 'show', False, 50 ] # nothing was saved meanwhile: the value still holds

def test_hidden_feed_stays_hidden_even_if_auto_in_config( browser, backend, show ):
    show( { 'a': text( refresh={ 'auto': False } ) } )
    setting( browser, 'a', 'view', 'hide' )
    press( browser, 'save' )
    show( { 'a': text( refresh={ 'auto': True, 'interval': 1 } ) } )
    assert settings_of( browser, 'a' )[:2] == [ 'hide', False ]

def test_hidden_feed_is_not_requested_until_shown( browser, backend, show ):
    show( feeds )
    ready( browser, feeds )
    setting( browser, 'a', 'view', 'hide' )
    press( browser, 'save' )
    backend.requests.clear()
    show( feeds )
    browser.wait( f'{output( "b" )} == "ok"' )
    time.sleep( 0.3 )
    assert count( backend, 'a' ) == 0
    browser.wait( 'document.getElementById( "hidden-count" ).textContent == "hidden: 1"' )
    command( browser, 'show' )
    browser.wait( f'{output( "a" )} == "ok"' )
    browser.wait( 'document.getElementById( "hidden-count" ).textContent == ""' )
    assert count( backend, 'a' ) == 1

def test_stopped_feed_is_not_polled_after_reload( browser, backend, show ):
    f = { 'a': text( refresh={ 'auto': True, 'interval': 0.1 } ) }
    show( f )
    ready( browser, f )
    setting( browser, 'a', 'auto refresh', False )
    press( browser, 'save' )
    show( f )
    ready( browser, f )
    backend.requests.clear()
    time.sleep( 0.5 )
    assert count( backend, 'a' ) == 0

def test_saved_interval_is_used( browser, backend, show ):
    show( feeds )
    setting( browser, 'a', 'refresh interval', '0.1' )
    press( browser, 'save' )
    show( feeds )
    backend.requests.clear()
    until( lambda: count( backend, 'a' ) > 5 )
    assert count( backend, 'b' ) <= 1

def test_settings_autosave( browser, backend, show ):
    show( feeds )
    setting( browser, None, 'autosave layout', True )
    setting( browser, 'a', 'view', 'compact' )
    assert not shown( browser, 'save' )
    show( feeds )
    assert settings_of( browser, 'a' )[0] == 'compact'

def test_reset_and_undo_settings( browser, backend, show ):
    show( feeds )
    setting( browser, 'a', 'view', 'compact' )
    setting( browser, 'b', 'refresh interval', '40' )
    press( browser, 'save' )
    setting( browser, 'b', 'auto refresh', False )
    command( browser, 'reset layout' )
    assert settings_of( browser, 'a' ) == settings_of( browser, 'b' ) == [ 'show', True, 50 ]
    press( browser, 'undo' )
    assert settings_of( browser, 'a' ) == [ 'compact', True, 50 ] and settings_of( browser, 'b' ) == [ 'show', False, 40 ]
    assert shown( browser, 'save' ) and not shown( browser, 'undo' ) # unsaved change is still unsaved

def test_no_undo_after_change( browser, backend, show ): # it would lose the change
    show( feeds )
    setting( browser, 'a', 'view', 'compact' )
    command( browser, 'reset layout' )
    assert shown( browser, 'undo' )
    setting( browser, 'b', 'view', 'compact' )
    assert not shown( browser, 'undo' )

def test_undo_of_saved( browser, backend, show ):
    show( feeds )
    setting( browser, 'a', 'view', 'compact' )
    press( browser, 'save' )
    command( browser, 'reset layout' )
    press( browser, 'undo' )
    assert not shown( browser, 'save' )

def test_odd_feed_names( browser, backend, show ):
    f = { n: text() for n in ( 'constructor', 'toString', 'a/b c' ) }
    show( f )
    ready( browser, f )
    assert not shown( browser, 'save' )
    setting( browser, 'constructor', 'view', 'compact' )
    press( browser, 'save' )
    show( f )
    assert [ settings_of( browser, n )[0] for n in f ] == [ 'compact', 'show', 'show' ]

@pytest.mark.parametrize( 'stream', [ endless ], indirect=True )
def test_hidden_stream_is_not_opened( browser, show, stream ):
    s = stream
    c = stream_config( s, True )
    def go(): show( c['feeds'], websocket=c['websocket'] )
    go()
    until( lambda: len( s.requests ) == 1 )
    setting( browser, 'f', 'show', False )
    press( browser, 'save' )
    go()
    time.sleep( 0.5 )
    assert len( s.requests ) == 1
    command( browser, 'show' )
    until( lambda: len( s.requests ) == 2 )

def test_no_storage( browser, backend, show ): # says so, does not hang or pretend
    show( four )
    ready( browser )
    browser.eval( '( Storage.prototype.setItem = () => { throw new Error( "full" ); }, 1 )' )
    drag( browser, 'a', 200, 300 )
    press( browser, 'save' )
    assert 'not saved' in notice( browser ) and shown( browser, 'save' )
    press_close = 'document.querySelector( "#notice button" ).click()'
    browser.eval( f'( {press_close}, 1 )' )
    assert notice( browser ) == ''
    setting( browser, None, 'autosave layout', True )
    assert 'not saved' in notice( browser ) and shown( browser, 'save' )
    moved = settled( browser )
    drag( browser, 'a', 40, 40 )
    assert settled( browser ) != moved
    save_as( browser, 'x' )
    assert 'not saved' in notice( browser ) and names( browser ) == [ 'default' ]
