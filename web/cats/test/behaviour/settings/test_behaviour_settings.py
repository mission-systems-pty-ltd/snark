'''settings of feeds, global commands'''

from common import *

def test_allow_input_auto( browser, backend, show ): # in the old frontend, switching auto refresh on stopped it
    show( { 'f': text( form={ 'fields': { 'x': 'a' } }, refresh={ 'interval': 0.1, 'auto': False, 'allow_input': True } ) } )
    click( browser, 'f', '⟳', shift=True )
    until( lambda: len( backend.requests ) > 4 )
    assert not browser.eval( f'{panel( "f" )}.querySelector( "input" ).readOnly' )

@pytest.mark.parametrize( 'path', [ 'f', 'a[0]/f', 'a/b' ] )
def test_panel_buttons( browser, backend, show, path ): # did nothing for nested feeds in the old frontend
    show( { 'a': [ { 'f': text() } ] } if path == 'a[0]/f' else { path: text( refresh={ 'interval': 60 } ) } )
    click( browser, path, '–' )
    assert browser.eval( f'{panel( path )}.querySelector( ".body" ).hidden' )
    click( browser, path, '+' )
    assert not browser.eval( f'{panel( path )}.querySelector( ".body" ).hidden' )
    click( browser, path, '×' )
    assert browser.eval( f'{panel( path )}.hidden' )
    setting( browser, path, 'auto refresh', True ) # shows it again
    assert not browser.eval( f'{panel( path )}.hidden' )
    click( browser, path, '⚙' )
    assert browser.eval( '[ ...document.querySelectorAll( "#menu details[open]" ) ].map( d => d.firstChild.textContent )' ) == [ path ]

def test_hide_stops_polling( browser, backend, show ):
    show( { 'f': text( refresh={ 'interval': 0.1, 'auto': True } ) } )
    until( lambda: len( backend.requests ) > 1 )
    click( browser, 'f', '×' )
    time.sleep( 0.2 )
    backend.requests.clear()
    time.sleep( 0.4 )
    assert backend.requests == []

def test_globals( browser, backend, show ):
    show( { 'a': text( refresh={ 'interval': 60, 'auto': False } ), 'b': [ { 'c': text( refresh={ 'interval': 60, 'auto': False } ) } ] } )
    paths = [ 'a', 'b[0]/c' ]
    state = lambda expression: [ browser.eval( f'{panel( p )}.{expression}' ) for p in paths ]
    for p in paths: browser.wait( f'{output( p )} == "ok"' ) # otherwise start would find the request still pending
    command( browser, 'start' )
    until( lambda: len( backend.requests ) == 4 )
    assert state( 'classList.contains( "auto" )' ) == [ True, True ]
    command( browser, 'stop' ); assert state( 'classList.contains( "auto" )' ) == [ False, False ]
    command( browser, 'compact' ); assert state( 'querySelector( ".body" ).hidden' ) == [ True, True ]
    command( browser, 'hide' ); assert state( 'hidden' ) == [ True, True ]
    command( browser, 'show' ); assert state( 'hidden' ) == [ False, False ]
    backend.responses.update( { 'a': '', 'b[0]/c': '' } )
    done( browser )
    command( browser, 'refresh' )
    until( lambda: state( 'classList.contains( "alert" )' ) == [ True, True ] )
    command( browser, 'clear alerts' ); assert state( 'classList.contains( "alert" )' ) == [ False, False ]
    done( browser )
    command( browser, 'disable alerting' ); command( browser, 'refresh' )
    until( lambda: len( backend.requests ) == 8 )
    done( browser )
    assert state( 'classList.contains( "alert" )' ) == [ False, False ]

def test_settings_change_feed( browser, backend, show ):
    show( { 'f': text( refresh={ 'interval': 60, 'auto': True } ) } )
    browser.wait( f'{output( "f" )} == "ok"' )
    setting( browser, 'f', 'url', f'http://127.0.0.1:{backend.port}/g' )
    until( lambda: count( backend, 'g' ) == 1 )
    setting( browser, 'f', 'refresh interval', '0.1' )
    until( lambda: count( backend, 'g' ) > 4 )

@pytest.mark.parametrize( 'interval', [ 60, 0 ] )
def test_url_changed_while_pending( browser, backend, show, interval ): # reply from the old url is not shown, the new one is requested at once
    backend.responses.update( { 'f': { 'body': 'old', 'delay': 0.7 }, 'g': 'new' } )
    show( { 'f': text( refresh={ 'interval': interval, 'auto': True } ) } )
    until( lambda: count( backend, 'f' ) == 1 )
    setting( browser, 'f', 'url', f'http://127.0.0.1:{backend.port}/g' )
    assert browser.wait( output( 'f' ), 4 ) == 'new'
    if interval == 0: until( lambda: count( backend, 'g' ) > 3 )
    else: assert count( backend, 'g' ) == 1
    assert count( backend, 'f' ) == 1
