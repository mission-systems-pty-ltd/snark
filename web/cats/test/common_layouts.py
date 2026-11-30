'''helpers for tests of layouts'''

from common import *

@pytest.fixture( autouse=True )
def window( browser ): browser.resize( 1200, 900 )

boxes = '''Object.fromEntries( [ ...document.querySelectorAll( ".panel:not([hidden])" ) ].map( p => [ p.dataset.feed, [ p.offsetLeft, p.offsetTop, p.offsetWidth, p.offsetHeight ] ] ) )'''

waiting = '''[ ...document.querySelectorAll( ".panel.pending:not([hidden])" ) ].some( p => !p.querySelector( "time" ).textContent.trim() )''' # no first reply yet: size will change

def settled( browser ): # after first replies and animations
    browser.wait( f'!{waiting}' )
    previous = None
    while True:
        current = browser.eval( boxes )
        if current == previous: return current
        previous = current
        time.sleep( 0.2 )

def overlapping( b ):
    b = list( b.values() )
    return [ ( p, q ) for i, p in enumerate( b ) for q in b[:i] if p[0] < q[0] + q[2] and q[0] < p[0] + p[2] and p[1] < q[1] + q[3] and q[1] < p[1] + p[3] ]

def handle( browser, path, selector='h2' ): return browser.eval( f'( r => [ r.x + 10, r.y + r.height / 2 ] )( {panel( path )}.querySelector( {json.dumps( selector )} ).getBoundingClientRect() )' )

def drag( browser, path, dx, dy, selector='h2', drop=True ):
    x, y = handle( browser, path, selector )
    points = [ ( x + dx * i / 5, y + dy * i / 5 ) for i in range( 6 ) ]
    browser.drag( points, drop )
    return points[-1]

four = { f: text() for f in 'abcd' }

def ready( browser, feeds=four ):
    for f in feeds: browser.wait( f'{output( f )} == "ok"' )
    return settled( browser )

def shown( browser, id ): return not browser.eval( f'document.getElementById( "{id}" ).hidden' )

def press( browser, id ): browser.eval( f'( document.getElementById( "{id}" ).click(), 1 )' )

slow = { 'auto': True, 'interval': 50 }
feeds = { 'a': text( refresh=slow ), 'b': text( refresh=slow ) }
legacy_key = 'snark.web.frontend.layout[config/web.frontend.json]'
key = 'snark.web.frontend.layouts[config/web.frontend.json]'

def stored( browser, k=key ): return json.loads( browser.eval( f'localStorage.getItem( {json.dumps( k )} )' ) or 'null' )

def store( browser, value, k=key ): browser.eval( f'( localStorage.setItem( {json.dumps( k )}, {json.dumps( json.dumps( value ) )} ), 1 )' )

def state( browser, path, caption ): return browser.eval( f'( () => {{ const i = [ ...[ ...document.querySelectorAll( "#menu details" ) ].find( d => d.firstChild.textContent == {json.dumps( path )} ).querySelectorAll( "label" ) ].find( l => l.firstChild.textContent == {json.dumps( caption )} ).lastChild; return i.type == "checkbox" ? i.checked : i.value; }} )()' )

def settings_of( browser, path ): return [ state( browser, path, 'view' ), state( browser, path, 'auto refresh' ), float( state( browser, path, 'refresh interval' ) ) ]

def notice( browser ): return browser.eval( '( n => n.hidden ? "" : n.firstElementChild.textContent )( document.getElementById( "notice" ) )' )

def answer( browser, caption, value=None ):
    browser.wait( '!!document.querySelector( "dialog.ask[open]" )' )
    if value is not None: browser.eval( f'( document.querySelector( "dialog.ask input" ).value = {json.dumps( value )}, 1 )' )
    browser.eval( f'( [ ...document.querySelectorAll( "dialog.ask button" ) ].find( b => b.textContent == {json.dumps( caption )} ).click(), 1 )' )

def closed( browser ): browser.wait( '!document.querySelector( "dialog.ask" )' )

def save_as( browser, name ): command( browser, 'save layout as' ); answer( browser, 'save', name ); closed( browser )

def names( browser ): return browser.eval( '[ ...document.getElementById( "layout" ).options ].map( o => o.value )' )

def current( browser ): return browser.eval( 'document.getElementById( "layout" ).value' )

def select( browser, name ): browser.eval( f'( s => {{ s.value = {json.dumps( name )}; s.dispatchEvent( new Event( "change" ) ); return 1; }} )( document.getElementById( "layout" ) )' )

def available( browser, caption ): return not browser.eval( f'[ ...document.querySelectorAll( "#menu .globals button" ) ].find( b => b.textContent == {json.dumps( caption )} ).disabled' )

def file( **kwargs ): return { 'type': 'snark-web-layout', 'version': 1, 'config': 'config/web.frontend.json', 'name': 'default', 'desktop': {}, 'phone': {}, 'settings': {}, **kwargs }

def load_file( browser, content, name='x.layout' ):
    content = content if isinstance( content, str ) else json.dumps( content )
    browser.eval( '( document.querySelector( "#notice button" ).click(), 1 )' ) # otherwise could see the previous notice
    browser.eval( f'''( () => {{ const d = new DataTransfer(), i = document.getElementById( "import" ); d.items.add( new File( [ {json.dumps( content )} ], {json.dumps( name )} ) ); i.files = d.files; i.dispatchEvent( new Event( "change" ) ); return 1; }} )()''' )
    browser.wait( '!document.getElementById( "notice" ).hidden' )

def exported( browser ):
    browser.eval( '''( () => { const create = URL.createObjectURL; URL.createObjectURL = b => { globalThis.blob = b; return create.call( URL, b ); }; HTMLAnchorElement.prototype.click = function() { globalThis.download = this.download; }; return 1; } )()''' )
    command( browser, 'export layout' )
    return browser.eval( 'globalThis.download' ), browser.eval( 'globalThis.blob.text()' )
