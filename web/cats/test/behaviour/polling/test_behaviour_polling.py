'''polling; sensitive to timing'''

from common import *

def test_polls_at_interval( browser, backend, show ):
    show( { 'f': text( refresh={ 'interval': 0.2, 'auto': True } ) } )
    until( lambda: len( backend.requests ) > 0 )
    time.sleep( 1.1 )
    assert 4 <= len( backend.requests ) <= 8

def test_interval_0_polls_one_at_a_time( browser, backend, show ):
    backend.responses['f'] = { 'body': 'ok', 'delay': 0.05 }
    show( { 'f': text( refresh={ 'interval': 0, 'auto': True } ) } )
    until( lambda: len( backend.requests ) >= 5 )
    assert backend.max_active == 1

def test_polls_do_not_overlap( browser, backend, show ):
    backend.responses['f'] = { 'body': 'ok', 'delay': 0.6 }
    show( { 'f': text( refresh={ 'interval': 0.1, 'auto': True } ) } )
    until( lambda: len( backend.requests ) == 1 )
    for _ in range( 3 ): click( browser, 'f', '⟳' ) # in the old frontend, manual refresh sent another request
    time.sleep( 0.2 )
    assert backend.max_active == 1

def test_poll_limit_leaves_room_for_commands( browser, backend, show ):
    feeds = { f'f{i}': text() for i in range( 8 ) }
    for f in feeds: backend.responses[f] = { 'body': 'ok', 'delay': 1.5 }
    show( { **feeds, 'command': text( form=form ) } )
    until( lambda: backend.active == 4 )
    click( browser, 'command', 'submit' )
    until( lambda: count( backend, 'command' ) == 1, 1 )
    assert sum( count( backend, f ) for f in feeds ) == 4
    until( lambda: sum( count( backend, f ) for f in feeds ) == 8, 6 ) # the others are polled eventually
    assert backend.max_active <= 5

def test_poll_limit_is_per_server( browser, site, backend, show ):
    import servers
    other = servers.backend()
    feeds = { f'f{i}': text() for i in range( 4 ) }
    for f in feeds: backend.responses[f] = { 'body': 'ok', 'delay': 1.5 }
    try:
        show( { **feeds, 'other': text( url=f'http://127.0.0.1:{other.port}/other' ) } )
        browser.wait( f'{output( "other" )} == "ok"', 1.2 )
    finally: other.close()

def test_timeout( browser, backend, show ):
    backend.responses['f'] = { 'body': 'late', 'delay': 2 }
    show( { 'f': text() }, timeout=200 )
    browser.wait( f'{panel( "f" )}.classList.contains( "alert" )', 1.5 )

def test_recovers( browser, backend, show ):
    backend.responses['f'] = { 'status': 500 }
    show( { 'f': text( refresh={ 'interval': 0.1, 'auto': True } ) } )
    browser.wait( f'{panel( "f" )}.classList.contains( "alert" )' )
    backend.responses['f'] = 'well\n'
    browser.wait( f'!{panel( "f" )}.classList.contains( "alert" ) && {output( "f" )} == "well"' )

def hide( browser, on ): browser.eval( f'( Object.defineProperty( document, "hidden", {{ value: {json.dumps( on )}, configurable: true }} ), document.dispatchEvent( new Event( "visibilitychange" ) ), 1 )' )

@pytest.mark.parametrize( 'interval', [ 0.1, 0 ] )
@pytest.mark.parametrize( 'enabled', [ True, False ] )
def test_poll_when_hidden( browser, backend, show, enabled, interval ):
    show( { 'f': text( refresh={ 'interval': interval, 'auto': True } ) } )
    setting( browser, None, 'poll when tab is hidden', enabled )
    hide( browser, True )
    time.sleep( 0.3 )
    backend.requests.clear()
    time.sleep( 0.5 )
    assert ( len( backend.requests ) > 0 ) == enabled
    backend.requests.clear()
    hide( browser, False )
    until( lambda: len( backend.requests ) > 1 )

def test_refreshes_at_once_when_visible_again( browser, backend, show ):
    show( { 'f': text( refresh={ 'interval': 1.5, 'auto': True } ) } )
    setting( browser, None, 'poll when tab is hidden', False )
    hide( browser, True )
    time.sleep( 1.8 ) # timer ticks at 1.5 and 3 s
    backend.requests.clear()
    hide( browser, False )
    until( lambda: len( backend.requests ) == 1, 0.5 )

def test_preferences_survive_reload( browser, site, backend, show ):
    show( { 'f': text() } )
    setting( browser, None, 'poll when tab is hidden', False )
    setting( browser, None, 'theme', 'light' )
    show( { 'f': text() } )
    assert browser.eval( 'document.documentElement.dataset.theme' ) == 'light'
    assert browser.eval( 'document.querySelector( "#menu .globals input" ).checked' ) is False
