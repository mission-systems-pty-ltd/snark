'''track'''

from common import *
from common_layouts import window

def painted( f ): return f'''( () => {{ const c = {panel( f )}.querySelector( ".track > canvas" ), d = c.getContext( "2d" ).getImageData( 0, 0, c.width, c.height ).data; let n = 0, x = 0, y = 0; for( let i = 3; i < d.length; i += 4 ) {{ if( d[i] > 128 ) {{ ++n; x += ( i >> 2 ) % c.width; y += Math.floor( ( i >> 2 ) / c.width ); }} }} return n > 0 && [ Math.round( x / n ), Math.round( y / n ), n ]; }} )()'''

@pytest.mark.parametrize( 'extent, point, expected', [
    ( '', '100,50', [ 100, 50 ] ),
    ( '-2,-1.5,2,1.5', '1,1', [ 300, 50 ] ),
    ( [ -2, -1.5, 2, 1.5 ], '1,1', [ 300, 50 ] ),
    ( 'config/extent.csv', '1,1', [ 300, 50 ] ),
    ( 'config/extent.world', '1,1', [ 300, 50 ] ) ] )
def test_track_extent( browser, site, backend, show, extent, point, expected ):
    site.configure( 'extent.csv', '-2,-1.5,2,1.5\n' )
    site.configure( 'extent.world', '0.01\n0\n0\n-0.01\n-2\n1.5\n' )
    backend.responses.update( { 'f': point, 'i.svg': svg_reply } )
    show( { 'f': { 'type': 'track', 'track': { 'image': f'http://127.0.0.1:{backend.port}/i.svg', 'extent': extent } } } )
    assert browser.wait( painted( 'f' ) )[:2] == expected

def test_track_trail_and_fading( browser, backend, show ):
    backend.responses.update( { 'f': '100,50', 'i.svg': svg_reply } )
    show( { 'f': { 'type': 'track', 'track': { 'image': f'http://127.0.0.1:{backend.port}/i.svg', 'trail': True, 'alpha_step': 0.2, 'draw_interval': 50 } } } )
    browser.wait( painted( 'f' ) )
    browser.wait( f'!{painted( "f" )}' ) # faded
    setting( browser, 'f', 'alpha step', '0' )
    for p in ( '100,100', '200,200' ): backend.responses['f'] = p; click( browser, 'f', '⟳' ); time.sleep( 0.05 ); done( browser )
    browser.wait( f'{painted( "f" )}?.slice( 0, 2 ).join() == "150,150"' )
    setting( browser, 'f', 'trail', False )
    browser.wait( f'{painted( "f" )}[0] == 200' )

def test_track_bad_image( browser, backend, show ):
    backend.responses['none.png'] = { 'status': 404 }
    show( { 'f': { 'type': 'track', 'track': { 'image': f'http://127.0.0.1:{backend.port}/none.png' } } } )
    assert 'image not loaded' in browser.wait( error( 'f' ) )
    click( browser, 'f', '⟳' )
    time.sleep( 0.3 )
    assert 'image not loaded' in browser.eval( error( 'f' ) ) # stays after the next response
