'''csv, csv-table'''

from common import *
from common_layouts import window

def test_csv_settings( browser, backend, show ):
    backend.responses['f'] = '1,2\n'
    show( { 'f': { 'type': 'csv-table', 'refresh': fast } } )
    browser.wait( has( 'f', 'td' ) )
    setting( browser, 'f', 'fields', 'a,b' )
    assert browser.eval( f'[ ...{panel( "f" )}.querySelectorAll( "th" ) ].map( e => e.textContent )' ) == [ 'a', 'b' ]
    setting( browser, 'f', 'max', ',1' )
    browser.wait( f'{panel( "f" )}.querySelectorAll( "td pre" )[1]?.style.color == "red"' )
    assert not browser.eval( f'{panel( "f" )}.classList.contains( "alert" )' )
    command( browser, 'enable alerting' )
    browser.wait( f'{panel( "f" )}.classList.contains( "alert" )' )
