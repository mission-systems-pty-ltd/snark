'''graph'''

from common import *
from common_layouts import window

def test_graph_alert_of_any_value( browser, backend, show ): # in the old frontend, the last value decided
    backend.responses['f'] = '9,1'
    show( { 'f': { 'type': 'graph', 'graph': { 'thresholds': [ { 'value': 5, 'color': 'green' } ] } } } )
    browser.wait( f'{panel( "f" )}.classList.contains( "alert" )' )

def test_graph_without_units( browser, backend, show ): # used to be: 100undefined
    show( { 'f': { 'type': 'graph' } } )
    assert browser.eval( f'[ ...{panel( "f" )}.querySelectorAll( ".graph-label" ) ].map( e => e.textContent )' ) == [ '100', '0' ]

def test_graph_more_values_than_series( browser, backend, show ): # used to throw
    backend.responses['f'] = '1,2,3'
    show( { 'f': { 'type': 'graph', 'graph': { 'series': [ { 'color': 'red' } ] } } } )
    browser.wait( f'{panel( "f" )}.querySelector( ".graph-text" ).textContent == "1 2 3"' )

@pytest.mark.parametrize( 'how', [ 'stacked', 'nonsense' ] )
def test_graph_how( browser, backend, show, how ):
    show( { 'f': { 'type': 'graph', 'graph': { 'how': how } }, 'good': text() } )
    assert f'graph/how: ' in browser.eval( f'{panel( "f" )}.textContent' )
    browser.wait( f'{output( "good" )} == "ok"' )

@pytest.mark.parametrize( 'width', [ 320, 360, 390, 1200 ] )
def test_graph_fits( browser, backend, show, width ): # on a phone, the latest bars were cut off
    backend.responses['f'] = '42'
    browser.resize( width, 800 )
    show( { 'f': { 'type': 'graph', 'graph': { 'units': 'V' } } } )
    browser.resize( width, 800 ) # chrome: each page is in a new tab
    browser.wait( f'{panel( "f" )}.querySelector( ".graph-text" ).textContent == "42V" && innerWidth == {width}' )
    sizes = browser.eval( f'''( o => [ o.scrollWidth - o.clientWidth, o.getBoundingClientRect().right - o.querySelector( ".graph-column:last-child .graph-bar" ).getBoundingClientRect().right, o.querySelector( ".graph-column:last-child" ).getBoundingClientRect().width ] )( {panel( "f" )}.querySelector( ".output" ) )''' )
    assert sizes[0] <= 0 and sizes[1] >= 0
    assert sizes[2] == 4 if width == 1200 else sizes[2] > 1
