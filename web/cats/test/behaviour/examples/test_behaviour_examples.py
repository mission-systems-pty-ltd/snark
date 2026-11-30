'''examples, also with the actual backend'''

import contextlib, shutil, socket, subprocess, urllib.request
from common import *

examples = sorted( p.parent for p in ( root / 'examples' ).glob( '*/frontend.json' ) )
assert examples

@pytest.mark.parametrize( 'directory', examples, ids=lambda d: d.name )
def test_example( browser, site, backend, directory ):
    frontend = json.loads( ( directory / 'frontend.json' ).read_text() )
    commands = json.loads( ( directory / 'backend.json' ).read_text() )
    frontend.pop( 'port', None )
    frontend['host'] = f'http://127.0.0.1:{backend.port}'
    site.configure( 'web.frontend.json', frontend )
    for path, config in frontend['feeds'].items(): backend.responses[path] = { 'start_stop': '{}', 'track': '1,1', 'map': '1,1' }.get( config.get( 'type' ), 'ok\n' )
    ( site.directory / 'examples' ).mkdir( exist_ok=True )
    if ( directory / 'image.svg' ).exists(): shutil.copy( directory / 'image.svg', site.directory / 'examples' )
    browser.open( site.url( 'cats.html' ) )
    paths = browser.wait( '[ ...document.querySelectorAll( ".panel" ) ].map( p => p.dataset.feed )' )
    errors = browser.eval( '[ ...document.querySelectorAll( ".panel > .body > .error:not([hidden])" ) ].map( e => e.textContent )' )
    assert errors == []
    streams = { path for path, config in frontend['feeds'].items() if config.get( 'type' ) == 'stream' }
    for path in set( paths ) - streams:
        node = commands
        for element in path.split( '/' ): node = node[element]
        assert 'command' in node

@contextlib.contextmanager
def webframes( directory ):
    if not shutil.which( 'snark-webframes' ) or not shutil.which( 'name-value-convert' ): pytest.skip( 'snark-webframes or name-value-convert not found' )
    port = driver.free_port()
    p = subprocess.Popen( [ 'snark-webframes', '--config=backend.json', f'--port={port}', '--host=localhost' ], stderr=subprocess.DEVNULL, cwd=directory )
    try:
        driver.retry( lambda: socket.create_connection( ( 'localhost', port ) ).close() )
        yield port
    finally: p.terminate(); p.wait()

@pytest.mark.parametrize( 'directory', examples, ids=lambda d: d.name )
def test_example_backend( tmp_path, directory ): # each command of the example produces output
    shutil.copytree( directory, tmp_path / 'example' )
    commands = json.loads( ( directory / 'backend.json' ).read_text() )
    def paths( node, prefix='' ):
        for k, v in node.items():
            if 'command' in v: yield prefix + k
            else: yield from paths( v, f'{prefix}{k}/' )
    with webframes( tmp_path / 'example' ) as port:
        for path in set( paths( commands ) ) - { 'failing' }:
            r = urllib.request.urlopen( f'http://localhost:{port}/{path}?_=1&x=1' )
            assert r.status == 200
            assert r.read(), path

def test_snark_webframes( browser, site, tmp_path ):
    ( tmp_path / 'backend.json' ).write_text( json.dumps( { 'cat': { 'command': 'cat' }, 'fail': { 'command': 'echo oops >&2; exit 1' }, 'a': { 'b': { 'command': 'echo nested' } } } ) )
    with webframes( tmp_path ) as port:
        feeds = { 'cat': text( form={ 'fields': { 'hello': 'world', 'n': 234, 'flag': True }, 'buttons': { 'names': [ 'go' ] } } ), 'fail': text( form=form ), 'a/b': text() }
        site.configure( 'web.frontend.json', { 'host': f'localhost:{port}', 'feeds': feeds } )
        browser.open( site.url( 'cats.html' ) )
        browser.wait( f'{output( "a/b" )} == "nested"' )
        click( browser, 'cat', 'go' )
        assert browser.wait( output( 'cat' ) ).split( '\n' ) == [ 'web/feeds/command=go', 'hello=world', 'n=234', 'flag=true' ]
        click( browser, 'fail', 'submit' )
        assert browser.wait( f'{message( "fail" )}.includes( "error" ) && {message( "fail" )}' ) == 'error: oops'

def test_map_example_precision( tmp_path ): # awk prints 6 digits by default: 100 metres
    with webframes( root / 'examples/map' ) as port:
        position = urllib.request.urlopen( f'http://localhost:{port}/tiles' ).read().decode().strip()
        assert [ len( v.partition( '.' )[2] ) for v in position.split( ',' ) ] == [ 6, 6 ]
