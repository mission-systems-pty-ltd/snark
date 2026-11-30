'''cats behaves as the old frontend: same requests, same content'''

import json, pathlib
import cases, driver

here = pathlib.Path( __file__ ).resolve().parent

expected = json.loads( ( here / 'expected.json' ).read_text() )

def comparable( feeds, browser ): # pixels were recorded in chrome, other browsers draw slightly differently
    if isinstance( browser, driver.chrome ): return feeds
    def without_pixels( extra ):
        if extra and len( extra ) == 4 and all( isinstance( e, int ) for e in extra ): return extra[:3] # track
        if extra and len( extra ) == 3 and isinstance( extra[2], list ) and len( extra[2] ) == 3: return [ *extra[:2], extra[2][:2] ] # grid
        return extra
    return { path: { **f, **( { 'extra': without_pixels( f['extra'] ) } if 'extra' in f else {} ) } for path, f in feeds.items() }

def names( suite ): return [ name for name in cases.cases if cases.suite( name ) == suite ]

def check( name, browser, site, backend ):
    actual = cases.replay( browser, 'cats', 'cats.html', site, backend, cases.cases[name] )
    assert len( actual ) == len( expected['cases'][name] )
    for i, ( a, e ) in enumerate( zip( actual, expected['cases'][name] ) ):
        assert a['requests'] == e['requests'], f'step {i}'
        if i in cases.cases[name].get( 'fixed', [] ): continue
        assert comparable( a['feeds'], browser ) == comparable( e['feeds'], browser ), f'step {i}'
