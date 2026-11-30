'''image, grid'''

from common import *
from common_layouts import window

def test_image_is_requested_once( browser, backend, show ):
    backend.responses['f'] = svg_reply
    show( { 'f': {} } )
    browser.wait( has( 'f', 'img' ) )
    time.sleep( 0.3 )
    assert count( backend, 'f' ) == 1

def test_image_submit( browser, backend, show ): # used to show a broken image
    backend.responses['f'] = svg_reply
    show( { 'f': { 'form': form } } )
    time.sleep( 0.2 )
    assert backend.requests == []
    click( browser, 'f', 'submit' )
    browser.wait( has( 'f', 'img' ) )
    assert 'x=a' in backend.requests[0]

def test_image_timeout( browser, backend, show ):
    backend.responses['f'] = { **svg_reply, 'delay': 1.5 }
    show( { 'f': {} }, timeout=200 )
    browser.wait( lost( 'f' ), 1.2 )

def test_small_image_is_enlarged( browser, backend, show ):
    backend.responses['f'] = { 'body': svg( width=20, height=10 ), 'type': 'image/svg+xml' }
    show( { 'f': {} } )
    browser.wait( has( 'f', 'img' ) )
    assert browser.eval( f'{panel( "f" )}.querySelector( "img" ).offsetWidth' ) > 200

@pytest.mark.parametrize( 'unlimited', [ False, True ] )
def test_large_image( browser, backend, show, unlimited ):
    backend.responses['f'] = { 'body': svg( width=2000, height=100 ), 'type': 'image/svg+xml' }
    show( { 'f': { 'ignore_size_limits': unlimited } } )
    browser.wait( has( 'f', 'img' ) )
    assert ( browser.eval( f'{panel( "f" )}.querySelector( "img" ).offsetWidth' ) == 2000 ) == unlimited
    assert browser.eval( 'document.documentElement.scrollWidth <= innerWidth' )

def test_grid_settings( browser, backend, show ):
    backend.responses['f'] = svg_reply
    show( { 'f': {} } )
    browser.wait( has( 'f', 'img' ) )
    assert not browser.eval( has( 'f', 'canvas.grid:not([hidden])' ) )
    setting( browser, 'f', 'grid: show', True )
    assert browser.eval( has( 'f', 'canvas.grid:not([hidden])' ) )
    setting( browser, 'f', 'grid: x step', '0.0001' ) # too dense to draw; must not hang
    assert browser.eval( '1' ) == 1
