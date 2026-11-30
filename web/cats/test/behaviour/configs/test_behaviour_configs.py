'''config files and their semantics'''

from common import *

@pytest.mark.parametrize( 'host, port, expected', [
    ( 'localhost', 7000, 'http://localhost:7000/' ),
    ( 'localhost:8000', 7000, 'http://localhost:8000/' ),
    ( 'https://localhost:8000', 7000, 'https://localhost:8000/' ),
    ( 'https://localhost', 7000, 'https://localhost:7000/' ),
    ( 'http://localhost:8080/my/custom/path', 7000, 'http://localhost:8080/my/custom/path/' ),
    ( 'http://localhost/my/custom/path', 7000, 'http://localhost:7000/my/custom/path/' ),
    ( '/my/custom/path', 7000, '/my/custom/path/' ) ] )
def test_base_url( browser, site, host, port, expected ): assert module( browser, site, 'config.js', f'm.base_url( {json.dumps( host )}, {port} )' ) == expected

@pytest.mark.parametrize( 'query, expected', [
    ( '?config=config/a.json', { 'config': 'config/a.json' } ),
    ( '?a=1&a=2&b', { 'a': [ '1', '2' ] } ),
    ( '?a=%22x%22&b=c+d', { 'a': 'x', 'b': 'c+d' } ),
    ( "?a='alert(1)'", { 'a': 'alert(1)' } ),
    ( '', {} ) ] )
def test_parse_query( browser, site, query, expected ): assert module( browser, site, 'config.js', f'm.parse_query( {json.dumps( query )} )' ) == expected

@pytest.mark.parametrize( 'files, requested, last, mobile, expected', [
    ( [], None, None, False, 'config/web.frontend.json' ),
    ( [], None, None, True, 'config/tab.frontend.json' ),
    ( [ 'config/a.json' ], None, None, False, 'config/a.json' ),
    ( [ 'config/a.json', 'config/web.frontend.json' ], None, None, False, 'config/web.frontend.json' ),
    ( [ 'config/a.json', 'config/b.json' ], None, 'config/b.json', False, 'config/b.json' ),
    ( [ 'config/a.json' ], None, 'config/gone.json', False, 'config/a.json' ),
    ( [ 'config/a.json' ], 'config/x.json', 'config/a.json', False, 'config/x.json' ) ] )
def test_choose( browser, site, files, requested, last, mobile, expected ): assert module( browser, site, 'config.js', f'm.choose( {json.dumps( [ files, requested, last, mobile ] )[1:-1]} )' ) == expected

def test_stroke_width( browser, site ):
    for value, expected in ( ( 0, 0 ), ( None, 2 ), ( 3, 3 ) ):
        track = {} if value is None else { 'stroke_width': value }
        assert module( browser, site, 'config.js', f'm.load( {json.dumps( { "port": 1, "feeds": { "f": { "type": "track", "track": track } } } )}, "h" ).feeds[0].config.track.stroke_width' ) == expected

def test_bing_key_in_feed( browser, site ):
    assert module( browser, site, 'config.js', 'm.load( { port: 1, feeds: { f: { type: "map", bing_maps_key: "k" } } }, "h" ).feeds[0].config.map.bing_maps_key' ) == 'k'
