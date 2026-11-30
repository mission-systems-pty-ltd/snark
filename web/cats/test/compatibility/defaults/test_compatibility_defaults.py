'''defaults in config; all the recorded cases are tested somewhere'''

import json
import pytest
import cases
from check import expected, here

def test_everything_recorded():
    assert set( cases.cases ) == set( expected['cases'] )
    assert set( cases.defaults ) == set( expected['defaults'] )

def test_every_case_has_a_suite(): assert { cases.suite( name ) for name in cases.cases } | { 'defaults' } == { p.parent.name for p in here.glob( '*/expected' ) }

@pytest.mark.parametrize( 'name', cases.defaults )
def test_defaults( name, browser, site, backend ):
    frontend = cases.substitute( { 'host': 'BARE', 'websocket': 'ws://127.0.0.1:1/endpoint', 'feeds': cases.defaults[name] }, backend.port )
    browser.open( site.url( 'cats/icon.svg' ) )
    actual = browser.eval( f'import( "{site.url( "cats/js/config.js" )}" ).then( m => Object.fromEntries( m.load( {json.dumps( frontend )}, "127.0.0.1" ).feeds.map( f => [ f.path, f.config ] ) ) )' )
    actual = cases.restore( actual, backend.port )
    assert all( actual[f] is not None for f in actual )
    assert actual == expected['defaults'][name]
