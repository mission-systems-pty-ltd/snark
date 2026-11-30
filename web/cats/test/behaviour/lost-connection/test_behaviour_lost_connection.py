'''last seen values; requests aborted by browser'''

from common import *
from common_layouts import window

@pytest.mark.parametrize( 'failure', [ drop, { 'status': 503 } ] )
@pytest.mark.parametrize( 'kind, options, reply, content', [
    ( 'text', {}, '42\n', '.output pre' ),
    ( 'csv', {}, '42,1\n', '.output pre' ),
    ( 'csv-table', {}, '42,1\n', '.output tbody' ),
    ( 'graph', {}, '42\n', '.graph-text' ) ] )
def test_keeps_last_values( browser, backend, show, kind, options, reply, content, failure ):
    backend.responses['f'] = reply
    show( { 'f': { 'type': kind, 'refresh': fast, **options } } )
    value = f'{panel( "f" )}.querySelector( {json.dumps( content )} ).textContent'
    browser.wait( f'{value}.includes( "42" )' )
    backend.responses['f'] = failure
    browser.wait( lost( 'f' ) )
    time.sleep( 0.3 )
    assert '42' in browser.eval( value )
    assert browser.eval( timestamp( 'f' ) ).startswith( 'connection lost; last seen' )
    assert browser.eval( f'{panel( "f" )}.classList.contains( "alert" )' ) # still an alert
    assert 'connections lost: 1' in browser.wait( '( s => s.includes( "lost" ) && s )( document.getElementById( "summary" ).textContent )' )
    backend.responses['f'] = reply.replace( '42', '43' )
    browser.wait( f'!{lost( "f" )} && {value}.includes( "43" )' )
    assert 'lost' not in browser.eval( timestamp( 'f' ) )

@pytest.mark.parametrize( 'when', [ 'before', 'during' ] )
def test_clears_values_if_chosen( browser, backend, show, when ):
    show( { 'f': text( refresh=fast ) } )
    browser.wait( f'{output( "f" )} == "ok"' )
    if when == 'before': setting( browser, None, 'keep last values when connection is lost', False )
    backend.responses['f'] = drop
    browser.wait( lost( 'f' ) )
    if when == 'during': setting( browser, None, 'keep last values when connection is lost', False )
    browser.wait( f'{output( "f" )}.trim() == ""' )

def test_failed_command_is_not_lost_connection( browser, backend, show ): # backend is there, its answer is: failed
    show( { 'f': text( refresh=fast ) } )
    browser.wait( f'{output( "f" )} == "ok"' )
    backend.responses['f'] = { 'status': 500 }
    browser.wait( f'{output( "f" )}.trim() == "" && !{lost( "f" )}' )

def test_last_seen_time_is_that_of_values( browser, backend, show ):
    begin = time.time()
    show( { 'f': text( refresh=fast ) } )
    browser.wait( f'{output( "f" )} == "ok"' )
    backend.responses['f'] = drop
    browser.wait( lost( 'f' ) )
    time.sleep( 2.6 )
    seen = browser.eval( timestamp( 'f' ) )
    assert seen in [ f'connection lost; last seen {s} s ago' for s in range( 2, round( time.time() - begin ) + 1 ) ]

def test_timeout_is_lost_connection( browser, backend, show ):
    show( { 'f': text( refresh=fast ) }, timeout=1000 )
    browser.wait( f'{output( "f" )} == "ok"' )
    backend.responses['f'] = { 'body': 'late', 'delay': 1.5 }
    browser.wait( f'{lost( "f" )} && {output( "f" )} == "ok"' )

def test_lost_from_the_start( browser, show ):
    show( { 'f': text() }, host=f'127.0.0.1:{driver.free_port()}' )
    browser.wait( lost( 'f' ) )
    assert 'last seen' not in browser.eval( timestamp( 'f' ) )

def test_lost_on_command( browser, backend, show ):
    show( { 'f': text( form=form ) } )
    click( browser, 'f', 'submit' )
    browser.wait( f'{output( "f" )} == "ok"' )
    backend.responses['f'] = drop
    click( browser, 'f', 'submit' )
    browser.wait( f'{message( "f" )}.includes( "no reply" )' )
    assert browser.eval( output( 'f' ) ) == 'ok'

def test_keeps_last_image( browser, backend, show ):
    backend.responses['f'] = svg_reply
    show( { 'f': { 'refresh': fast } } )
    browser.wait( has( 'f', 'img' ) )
    backend.responses['f'] = drop
    browser.wait( lost( 'f' ) )
    assert browser.eval( f'{panel( "f" )}.querySelector( "img" ).naturalWidth' ) == 400
    setting( browser, None, 'keep last values when connection is lost', False )
    browser.wait( f'!{has( "f", "img" )}' )

def test_keep_last_is_remembered( browser, backend, show ):
    show( { 'f': text() } )
    setting( browser, None, 'keep last values when connection is lost', False )
    show( { 'f': text( refresh=fast ) } )
    browser.wait( f'{output( "f" )} == "ok"' )
    backend.responses['f'] = drop
    browser.wait( f'{lost( "f" )} && {output( "f" )}.trim() == ""' )

# ---------- requests aborted by browser, e.g. by chrome, when an extension is being installed ----------

abort_twice = '( () => { let n = 0; const send = XMLHttpRequest.prototype.send; XMLHttpRequest.prototype.send = function() { send.call( this ); if( ++n == 2 ) { XMLHttpRequest.prototype.send = send; } this.abort(); }; return 1; } )()'
abort_next = '( () => { const send = XMLHttpRequest.prototype.send; XMLHttpRequest.prototype.send = function() { XMLHttpRequest.prototype.send = send; send.call( this ); this.abort(); }; return 1; } )()'

def test_aborted_poll_does_not_stop_polling( browser, backend, show ):
    show( { 'f': text( refresh=fast ) } )
    browser.wait( f'{output( "f" )} == "ok"' )
    browser.eval( abort_next )
    time.sleep( 0.4 )
    backend.responses['f'] = 'still here'
    browser.wait( f'{output( "f" )} == "still here"' )

def test_aborted_command_says_so( browser, backend, show ):
    show( { 'f': text( form=form ) } )
    browser.eval( abort_next )
    click( browser, 'f', 'submit' )
    browser.wait( f'{message( "f" )}.includes( "no reply, command may have run" )' )
    time.sleep( 0.3 )
    assert count( backend, 'f' ) <= 1 # never resent
    click( browser, 'f', 'submit' ) # button is not stuck
    browser.wait( f'{output( "f" )} == "ok"' )

def test_aborted_config_is_requested_again( browser, site, backend, show ):
    site.configure( 'b.json', { 'host': f'127.0.0.1:{backend.port}', 'feeds': { 'other': text() } } )
    show( { 'f': text() } )
    browser.wait( f'{output( "f" )} == "ok"' )
    browser.eval( abort_twice )
    browser.eval( '( () => { const s = document.getElementById( "config" ); s.value = "config/b.json"; s.dispatchEvent( new Event( "change" ) ); return 1; } )()' )
    browser.wait( f'{output( "other" )} == "ok"' )

@pytest.mark.parametrize( 'theme', [ 'dark', 'light' ] )
@pytest.mark.parametrize( 'has_alert', [ True, False ] )
def test_dashed_border_is_visible( browser, backend, show, has_alert, theme ): # used to be red on red, if there was an alert
    show( { 'f': text( refresh=fast, alert=has_alert ) } )
    setting( browser, None, 'theme', theme )
    browser.wait( f'{output( "f" )} == "ok"' )
    backend.responses['f'] = drop
    browser.wait( lost( 'f' ) )
    style, border, background = browser.eval( f'( s => [ s.borderTopStyle, s.borderTopColor, s.backgroundColor ] )( getComputedStyle( {panel( "f" )} ) )' )
    assert style == 'dashed'
    r = lambda c: [ int( v ) for v in c[c.index( '(' ) + 1:-1].split( ',' )[:3] ]
    assert sum( abs( a - b ) for a, b in zip( r( border ), r( background ) ) ) > 150
