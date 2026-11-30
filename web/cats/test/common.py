'''helpers for tests of cats in browser'''

import base64, json, pathlib, time
import pytest
import driver, servers

root = pathlib.Path( __file__ ).resolve().parents[1]

def text( **kwargs ): return { 'type': 'text', **kwargs }

form = { 'fields': { 'x': 'a' }, 'buttons': { 'show': True } }

def panel( path ): return f'document.querySelector( `[data-feed=${{ CSS.escape( {json.dumps( path )} ) }}]` )'

def output( path ): return f'{panel( path )}?.querySelector( ".output pre" )?.textContent'

def button( path, caption ): return f'[ ...{panel( path )}.querySelectorAll( "button" ) ].find( b => b.textContent == {json.dumps( caption )} )'

def click( browser, path, caption, shift=False ): browser.eval( f'( {button( path, caption )}.dispatchEvent( new MouseEvent( "click", {{ bubbles: true, cancelable: true, shiftKey: {json.dumps( shift )} }} ) ), 1 )' )

def message( path ): return f'{panel( path )}.querySelector( ".message" ).textContent'

def setting( browser, path, caption, value ):
    key = 'checked' if isinstance( value, bool ) else 'value'
    scope = 'document.querySelector( "#menu .globals" )' if path is None else f'[ ...document.querySelectorAll( "#menu details" ) ].find( d => d.firstChild.textContent == {json.dumps( path )} )'
    browser.eval( f'( () => {{ const l = [ ...{scope}.querySelectorAll( "label" ) ].find( l => l.firstChild.textContent == {json.dumps( caption )} ); l.lastChild.{key} = {json.dumps( value )}; l.lastChild.dispatchEvent( new Event( "change" ) ); return 1; }} )()' )

def command( browser, caption ): browser.eval( f'( [ ...document.querySelectorAll( "#menu .globals button" ) ].find( b => b.textContent == {json.dumps( caption )} ).click(), 1 )' )

@pytest.fixture
def show( browser, site, backend ):
    def f( feeds, query='', **kwargs ):
        if 'host' not in kwargs and 'port' not in kwargs: kwargs['host'] = f'http://127.0.0.1:{backend.port}'
        site.configure( 'web.frontend.json', { 'feeds': feeds, **kwargs } )
        browser.open( site.url( 'cats.html' + query ) )
        browser.wait( '!!document.querySelector( ".panel" )' )
    return f

def done( browser ): browser.wait( '!document.querySelector( ".panel.pending" )' ) # no polls in progress: refresh would be ignored otherwise

def count( backend, path ): return sum( r.partition( '?' )[0].strip( '/' ) == path for r in backend.requests )

def until( condition, seconds=5 ):
    deadline = time.time() + seconds
    while not condition():
        assert time.time() < deadline, 'timed out'
        time.sleep( 0.02 )

def module( browser, site, name, expression ): return browser.eval( f'import( "{site.url( f"cats/js/{name}" )}" ).then( m => {expression} )' )

drop = { 'drop': True } # reply: connection dropped
fast = { 'interval': 0.1, 'auto': True }
svg = lambda color='gray', width=400, height=300: f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}"><rect width="{width}" height="{height}" fill="{color}"/></svg>'
svg_reply = { 'body': svg(), 'type': 'image/svg+xml' }
lost = lambda f: f'{panel( f )}.classList.contains( "lost" )'
timestamp = lambda f: f'{panel( f )}.querySelector( "time" ).textContent'
has = lambda f, selector: f'!!{panel( f )}.querySelector( {json.dumps( selector )} )'
error = lambda f: f'[ ...{panel( f )}.querySelectorAll( ".body > .error:not([hidden])" ) ].map( e => e.textContent ).join()'

# streams

def frame( color, n=0 ): return 'data:image/svg+xml;base64,' + base64.b64encode( ( svg( color ) + f'<!-- {n} -->' ).encode() ).decode()

def endless( path ):
    n = 0
    while 'count=1' not in path or n < 1: yield frame( 'gray', n ); n += 1

@pytest.fixture
def stream( request ):
    s = servers.stream( getattr( request, 'param', endless ) )
    yield s
    s.close()

image = lambda f: f'{panel( f )}.querySelector( "img:not([hidden])" )'
def stream_config( s, autoplay, **kwargs ): return { 'feeds': { 'f': { 'type': 'stream', 'stream': { 'autoplay': autoplay }, **kwargs } }, 'websocket': f'ws://127.0.0.1:{s.port}/x' }

# maps

def tile( site ): site.configure( 't.svg', svg( 'green', 256, 256 ) ); return 'config/t.svg?z={z}&x={x}&y={y}' # same origin, otherwise pixels cannot be read
