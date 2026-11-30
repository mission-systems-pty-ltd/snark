'''stream'''

from common import *
from common_layouts import window

def test_stream_autoplay( browser, show, stream ):
    show( **stream_config( stream, True ) )
    first = browser.wait( f'{image( "f" )}?.src' )
    browser.wait( f'{image( "f" )}.src != {json.dumps( first )}' )
    assert stream.requests == [ '/x?xpath=f&data_uri=true' ]
    click( browser, 'f', '⟳', shift=True ) # stop
    time.sleep( 0.2 )
    stopped = browser.eval( f'{image( "f" )}.src' )
    time.sleep( 0.2 )
    assert browser.eval( f'{image( "f" )}.src' ) == stopped and not browser.eval( lost( 'f' ) )
    click( browser, 'f', '⟳', shift=True ) # start
    until( lambda: len( stream.requests ) == 2 )

def test_stream_single_frames( browser, show, stream ):
    show( **stream_config( stream, False ) )
    browser.wait( f'{image( "f" )}?.src' )
    assert stream.requests == [ '/x?xpath=f&data_uri=true&count=1' ]
    time.sleep( 0.3 )
    click( browser, 'f', '⟳' )
    until( lambda: len( stream.requests ) == 2 )
    assert not browser.eval( lost( 'f' ) )

def three( path ): return [ frame( 'gray', i ) for i in range( 3 ) ]

@pytest.mark.parametrize( 'stream', [ three ], indirect=True )
def test_stream_keeps_last_frame( browser, show, stream ):
    show( **stream_config( stream, True ) )
    browser.wait( lost( 'f' ) )
    assert browser.eval( f'{image( "f" )}.naturalWidth' ) == 400
    assert 'last seen' in browser.eval( timestamp( 'f' ) )
    setting( browser, None, 'keep last values when connection is lost', False )
    assert browser.eval( f'{image( "f" )}' ) is None

def test_stream_globals( browser, show, stream ):
    show( **stream_config( stream, False ) )
    browser.wait( f'{image( "f" )}?.src' )
    command( browser, 'start' )
    until( lambda: len( stream.requests ) == 2 and 'count' not in stream.requests[1] )
    command( browser, 'compact' )
    assert not browser.eval( f'{panel( "f" )}.hidden' )
    command( browser, 'hide' )
    assert browser.eval( f'{panel( "f" )}.hidden' )
    command( browser, 'show' )
    assert not browser.eval( f'{panel( "f" )}.hidden' )
    for c in ( 'refresh', 'stop', 'enable alerting', 'disable alerting', 'clear alerts' ): command( browser, c )

def test_hidden_stream_is_closed( browser, show, stream ):
    show( **stream_config( stream, True ) )
    browser.wait( f'{image( "f" )}?.src' )
    click( browser, 'f', '×' )
    time.sleep( 0.2 )
    last = browser.eval( f'{image( "f" )}.src' )
    time.sleep( 0.2 )
    assert browser.eval( f'{image( "f" )}.src' ) == last

def test_stream_grid( browser, show, stream ):
    show( **stream_config( stream, False, grid={} ) )
    browser.wait( f'{panel( "f" )}.querySelector( "canvas.grid:not([hidden])" )?.width == 400' )

def test_stream_without_server( browser, show ):
    show( { 'f': { 'type': 'stream', 'url': f'ws://127.0.0.1:{driver.free_port()}/x' } } )
    browser.wait( lost( 'f' ) )
