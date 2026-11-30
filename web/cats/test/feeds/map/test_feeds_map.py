'''map'''

from common_layouts import *

ol_map = lambda f: f'document.querySelector( ".panel[data-feed={f}] .map .ol-viewport" )'

def dots( f, color ): return f'''( () => {{ let n = 0; for( const c of {panel( f )}.querySelectorAll( ".map canvas" ) ) {{ const d = c.getContext( "2d" ).getImageData( 0, 0, c.width, c.height ).data; for( let i = 0; i < d.length; i += 4 ) {{ if( {color} ) {{ ++n; }} }} }} return n; }} )()'''

red = 'd[i] > 240 && d[i+1] < 20 && d[i+2] < 20'
green = 'd[i] < 10 && d[i+1] > 100 && d[i+2] < 10'
gray = 'd[i] == 128 && d[i+1] == 128 && d[i+2] == 128'
style = { 'fill': '#ff0000', 'stroke': '#ff0000', 'radius': 10 }

def test_map_tiles( browser, site, backend, show ):
    backend.responses['f'] = '151.2,-33.9\n'
    show( { 'f': { 'type': 'map', 'map': { 'tiles': tile( site ), **style }, 'refresh': fast } } )
    browser.wait( f'{dots( "f", red )} > 100 && {dots( "f", green )} > 1000', 15 )
    assert browser.eval( error( 'f' ) ) == ''

@pytest.mark.parametrize( 'extent', [ '0,0,400,300', [ 0, 0, 400, 300 ], '' ] )
def test_map_image( browser, site, backend, show, extent ):
    site.configure( 'i.svg', svg() )
    backend.responses.update( { 'f': '200,150' } )
    show( { 'f': { 'type': 'map', 'map': { 'image': 'config/i.svg', 'extent': extent, **style }, 'refresh': fast } } )
    browser.wait( f'{dots( "f", red )} > 100 && {dots( "f", gray )} > 1000', 15 )

@pytest.mark.parametrize( 'name, content', [ ( 'extent.csv', '151,-34,152,-33\n' ), ( 'extent.world', '0.0025\n0\n0\n-0.00333333\n151\n-33\n' ) ] )
def test_map_image_extent_file( browser, site, backend, show, name, content ): # degrees
    site.configure( name, content )
    site.configure( 'i.svg', svg() )
    backend.responses.update( { 'f': '151.5,-33.5' } )
    show( { 'f': { 'type': 'map', 'map': { 'image': 'config/i.svg', 'extent': f'config/{name}', **style }, 'refresh': fast } } )
    browser.wait( f'{dots( "f", red )} > 100 && {dots( "f", gray )} > 1000', 15 )

def test_map_trail( browser, site, backend, show ):
    site.configure( 'i.svg', svg() )
    backend.responses.update( { 'f': '100,100' } )
    show( { 'f': { 'type': 'map', 'map': { 'image': 'config/i.svg', 'extent': '0,0,400,300', 'trail': True, **style }, 'refresh': fast } } )
    one = browser.wait( dots( 'f', red ), 15 )
    backend.responses['f'] = '150,100'
    browser.wait( f'{dots( "f", red )} > 1.8 * {one}' )
    setting( browser, 'f', 'trail', False )
    browser.wait( f'{dots( "f", red )} < 1.2 * {one}' )

def test_map_bad_image( browser, backend, show ):
    show( { 'f': { 'type': 'map', 'map': { 'image': 'config/none.png' }, 'refresh': fast } } )
    assert 'image not loaded' in browser.wait( error( 'f' ), 15 )
    time.sleep( 0.3 )
    assert 'image not loaded' in browser.eval( error( 'f' ) )

def test_map_aerial_without_key_says_so( browser, backend, show ):
    show( { 'f': { 'type': 'map' } } )
    browser.wait( f'{panel( "f" )}.textContent.includes( "no aerial imagery without bing maps key" )', 15 )

def test_map_bad_point( browser, site, backend, show ):
    backend.responses['f'] = 'nonsense'
    show( { 'f': { 'type': 'map', 'map': { 'tiles': tile( site ) }, 'refresh': fast } } )
    assert 'expected longitude,latitude' in browser.wait( error( 'f' ), 15 )

def test_map_library_is_loaded_only_if_needed( browser, backend, show ):
    show( { 'f': text() } )
    browser.wait( f'{output( "f" )} == "ok"' )
    assert not browser.eval( '!!globalThis.ol' )

def test_dragging_map_does_not_drag_panel( browser, site, backend, show ):
    show( { 'f': { 'type': 'map', 'map': { 'tiles': tile( site ) } } } )
    browser.wait( f'!!{panel( "f" )}.querySelector( ".ol-viewport" )', 15 )
    before = settled( browser )
    drag( browser, 'f', 100, 100, '.map' )
    assert settled( browser ) == before
