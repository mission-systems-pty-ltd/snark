'''page as a whole'''

import shutil
from common import *

def test_lists_configs( browser, site, backend, show ):
    site.configure( 'b.json', { 'port': 1, 'feeds': {} } )
    show( { 'f': text() } )
    assert browser.eval( '[ ...document.getElementById( "config" ).options ].map( o => o.value )' ) == [ 'config/b.json', 'config/web.frontend.json' ]

def test_switches_config( browser, site, backend, show ):
    site.configure( 'b.json', { 'host': f'127.0.0.1:{backend.port}', 'feeds': { 'other': text() } } )
    show( { 'a[0]/x': text( refresh={ 'interval': 0.1, 'auto': True } ) } )
    until( lambda: len( backend.requests ) > 2 )
    browser.eval( '( () => { const s = document.getElementById( "config" ); s.value = "config/b.json"; s.dispatchEvent( new Event( "change" ) ); return 1; } )()' )
    browser.wait( f'{output( "other" )} == "ok"' )
    time.sleep( 0.3 )
    backend.requests.clear()
    time.sleep( 0.5 )
    assert backend.requests == [] # the old frontend kept polling
    browser.open( site.url( 'cats.html' ) ) # last config is remembered
    browser.wait( f'{output( "other" )} == "ok"' )

def test_query_selects_config( browser, site, backend, show ):
    site.configure( 'b.json', { 'host': f'127.0.0.1:{backend.port}', 'feeds': { 'other': text() } } )
    show( { 'f': text() }, '?config=config/b.json' )
    browser.wait( f'{output( "other" )} == "ok"' )

@pytest.mark.parametrize( 'content, expected', [
    ( '{ bad', 'error reading config/web.frontend.json' ),
    ( { 'feeds': {} }, 'please specify either host or port' ) ] )
def test_bad_config( browser, site, content, expected ):
    site.configure( 'web.frontend.json', content )
    browser.open( site.url( 'cats.html' ) )
    assert expected in browser.wait( 'document.querySelector( ".panel" )?.textContent' )

def test_missing_config( browser, site ):
    browser.open( site.url( 'cats.html?config=config/none.json' ) )
    assert 'error reading config/none.json' in browser.wait( 'document.querySelector( ".panel" )?.textContent' )

def test_bad_feed_does_not_affect_others( browser, backend, show ):
    show( { 'bad': { 'type': 'nonsense' }, 'stream': { 'type': 'stream' }, 'good': text() } )
    browser.wait( f'{output( "good" )} == "ok"' )
    assert 'unrecognised feed type: nonsense' in browser.eval( f'{panel( "bad" )}.textContent' )
    assert 'please specify websocket' in browser.eval( f'{panel( "stream" )}.textContent' )

@pytest.mark.parametrize( 'path', [ 'a b', 'a.b', 'a#b', 'a"b', "a'b", '<b>a</b>', '1', 'é' ] )
def test_odd_feed_names( browser, backend, show, path ):
    show( { path: text() } )
    browser.wait( f'{output( path )} == "ok"' )
    assert browser.eval( f'{panel( path )}.querySelector( "h2" ).textContent' ) == path

def test_captions_are_lowercase( browser, backend, show ):
    show( { 'Feed': text( form={ 'fields': { 'Field': 1 }, 'buttons': { 'names': [ 'Start' ] } } ) } )
    captions = browser.eval( '[ ...document.querySelectorAll( "button, summary, #menu label span" ) ].map( e => e.textContent )' )
    assert [ c for c in captions if c != c.lower() and c != 'Feed' ] == []
    assert browser.eval( f'{panel( "Feed" )}.querySelector( "h2" ).textContent' ) == 'Feed' # names are data
    assert browser.eval( f'{panel( "Feed" )}.querySelector( "label span" ).textContent' ) == 'Field'
    click( browser, 'Feed', 'start' )
    until( lambda: 'command=Start' in ''.join( backend.requests ) )

def test_works_at_custom_path( browser, site, backend ):
    ( site.directory / 'my' ).mkdir( exist_ok=True )
    link = site.directory / 'my/path'
    if not link.exists(): link.symlink_to( site.directory )
    site.configure( 'web.frontend.json', { 'host': f'127.0.0.1:{backend.port}', 'feeds': { 'f': text() } } )
    browser.open( site.url( 'my/path/cats.html' ) )
    browser.wait( f'{output( "f" )} == "ok"' )

@pytest.mark.parametrize( 'width, expected', [ ( None, 400 ), ( 600, 600 ) ] )
def test_form_width( browser, backend, show, width, expected ):
    show( { 'f': text( form=form, **( {} if width is None else { 'width': width } ) ) } )
    click( browser, 'f', 'submit' )
    browser.wait( f'{output( "f" )} == "ok"' )
    assert browser.eval( f'[ "form", ".output" ].map( s => {panel( "f" )}.querySelector( s ).offsetWidth )' ) == [ expected, expected ]

@pytest.mark.parametrize( 'name, broken', [ ( 'main.js', True ), ( 'form.js', True ), ( None, False ) ] )
def test_says_if_not_loaded( browser, site, backend, name, broken ): # otherwise it would be just a blank page
    directory = site.directory / f'broken-{name}'
    if not directory.exists(): shutil.copytree( root / 'frontend', directory )
    if name: ( directory / 'cats/js' / name ).unlink( missing_ok=True )
    browser.navigate( site.url( f'broken-{name}/cats.html' ) )
    browser.wait( f'document.getElementById( "load-error" ).hidden != {json.dumps( broken )}' )
    time.sleep( 0.2 )
    assert browser.eval( 'document.getElementById( "load-error" ).hidden' ) != broken
