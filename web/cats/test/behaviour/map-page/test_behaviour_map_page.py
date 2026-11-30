'''cats-map.html'''

import struct
from common import *
from common_layouts import window


page_map = 'globalThis.cats_map?.getLayers().getArray()'
names = '[ ...document.querySelectorAll( "#layers li span" ) ].map( e => e.textContent )'

@pytest.fixture
def open_map( browser, site, backend ):
    import urllib.parse
    def f( config=None, **query ):
        site.configure( 'points.csv', 'a,-33.1,151.1\nb,-33.2,151.2\nc,-33.3,151.3\n' )
        ( site.directory / 'config/points.bin' ).write_bytes( b''.join( struct.pack( '<qdd', 0, -33 - i / 10, 151 + i / 10 ) for i in range( 1, 4 ) ) )
        site.configure( 'i.svg', svg() )
        site.configure( 'i.svgw', '0.0025\n0\n0\n-0.0033333\n151\n-33\n' )
        site.configure( 'map.json', { 'tiles': tile( site ), **( config or {} ) } )
        browser.open( site.url( 'cats-map.html?' + '&'.join( f'{k}={urllib.parse.quote( v )}' for k, vs in query.items() for v in ( vs if isinstance( vs, list ) else [ vs ] ) ) ) )
        browser.wait( f'!!{page_map}', 15 )
    return f

coordinates = '''cats_map.getLayers().getArray().filter( l => l.getSource().getFeatures ).map( l => l.getSource().getFeatures()[0].getGeometry().clone().transform( "EPSG:3857", "EPSG:4326" ).getCoordinates().flat( l.getSource().getFeatures()[0].getGeometry().getType() == "MultiPoint" ? 0 : 1 ).map( p => p.map( v => +v.toFixed( 6 ) ) ) )'''
expected_points = [ [ 151.1, -33.1 ], [ 151.2, -33.2 ], [ 151.3, -33.3 ] ]

@pytest.mark.parametrize( 'layer', [
    { 'filename': 'config/points.csv', 'fields': ',latitude,longitude' },
    { 'filename': 'config/points.csv', 'fields': ',latitude,longitude', 'geometry': 'point' },
    { 'filename': 'config/points.bin', 'fields': 't,latitude,longitude', 'binary': 't,2d' } ] )
def test_map_page_csv( browser, open_map, layer ):
    open_map( { 'layers': [ layer ] } )
    browser.wait( f'{coordinates}.length == 1' )
    assert browser.eval( coordinates ) == [ expected_points ]

def test_map_page_query( browser, open_map ):
    open_map( layer=[ 'filename=config/points.csv;fields=,latitude,longitude', 'image=config/i.svg' ] )
    browser.wait( f'{page_map}.length == 3' )
    assert browser.eval( names ) == [ '2: config/i.svg', '1: config/points.csv' ]

def test_map_page_short_query( browser, open_map ):
    open_map( filename='config/points.csv', fields=',latitude,longitude' )
    browser.wait( f'{coordinates}.length == 1' )

def test_map_page_list( browser, open_map ):
    open_map( { 'layers': [ { 'image': 'config/i.svg' }, { 'filename': 'config/points.csv', 'fields': ',latitude,longitude' } ] } )
    browser.wait( f'{page_map}.length == 3' )
    z = f'{page_map}.filter( l => l.getZIndex() > 0 ).sort( ( a, b ) => a.getZIndex() - b.getZIndex() ).map( l => l.getSource().getFeatures ? "csv" : "image" )'
    assert browser.eval( z ) == [ 'image', 'csv' ] # in the old page, image and csv together did not work
    press = lambda i, caption: browser.eval( f'( [ ...document.querySelectorAll( "#layers li" )[{i}].querySelectorAll( "button" ) ].find( b => b.textContent == "{caption}" ).click(), 1 )' )
    press( 0, '↓' )
    assert browser.eval( z ) == [ 'csv', 'image' ]
    press( 1, '↑' )
    assert browser.eval( z ) == [ 'image', 'csv' ]
    browser.eval( '( document.querySelector( "#layers li input" ).click(), 1 )' )
    assert browser.eval( f'{page_map}.find( l => l.getSource().getFeatures ).getVisible()' ) is False
    press( 0, '×' )
    assert browser.eval( f'{page_map}.length' ) == 2

def test_map_page_fits( browser, open_map ):
    open_map( { 'layers': [ { 'filename': 'config/points.csv', 'fields': ',latitude,longitude' } ] } )
    browser.wait( f'{coordinates}.length == 1' )
    e = browser.eval( 'ol.proj.transformExtent( cats_map.getView().calculateExtent(), "EPSG:3857", "EPSG:4326" )' )
    assert e[0] < 151.1 and e[2] > 151.3 and e[1] < -33.3 and e[3] > -33.1 and e[3] - e[1] < 0.5

@pytest.mark.parametrize( 'layer, expected', [
    ( { 'filename': 'config/none.csv', 'fields': 'latitude,longitude' }, 'error' ),
    ( { 'filename': 'config/points.csv', 'fields': 'x,y' }, 'expected fields latitude,longitude' ),
    ( { 'filename': 'config/points.bin', 'fields': 'latitude,longitude', 'binary': '2z' }, 'invalid binary format' ),
    ( {}, 'please specify filename or image' ) ] )
def test_map_page_errors( browser, open_map, layer, expected ):
    open_map( { 'layers': [ layer ] } )
    browser.wait( f'[ ...document.querySelectorAll( "#layers .error:not([hidden])" ) ].some( e => e.textContent.includes( {json.dumps( expected )} ) )' )

@pytest.mark.parametrize( 'lines, expected', [ ( [ [ 170, 1 ], [ 179, 1 ], [ -179, 1 ], [ -170, 1 ] ], [ 2, 2 ] ), ( [ [ 0, 0 ], [ 1, 1 ] ], [ 2 ] ) ] )
def test_map_page_antimeridian( browser, site, lines, expected ):
    assert module( browser, site, 'map/csv.js', f'm.split_lines( {json.dumps( lines )} ).map( l => l.length )' ) == expected

def test_map_page_zero_coordinates( browser, site ): # the old page stopped at longitude or latitude 0
    assert module( browser, site, 'map/csv.js', 'm.read_points( "0,10\\n5,0\\n", "longitude,latitude" )' ) == [ [ 0, 10 ], [ 5, 0 ] ]
