'''shared default'''

from common_layouts import *

def test_shared_default( browser, site, backend, show ):
    site.configure( 'web.frontend.json.layout', file( desktop={ 'a': { 'x': 10, 'y': 15 } }, settings={ 'b': { 'view': { 'value': 'compact', 'base': 'show' } } } ) )
    show( four )
    b = settled( browser )
    assert b['a'][:2] == [ 200, 300 ] and settings_of( browser, 'b' )[0] == 'compact'
    assert not shown( browser, 'save' ) and notice( browser ) == ''
    assert browser.eval( '[ ...document.getElementById( "config" ).options ].map( o => o.value )' ) == [ 'config/web.frontend.json' ]

def test_own_layout_takes_precedence_over_shared( browser, site, backend, show ):
    site.configure( 'web.frontend.json.layout', file( desktop={ 'a': { 'x': 10, 'y': 15 } } ) )
    show( four )
    shared = ready( browser )
    drag( browser, 'a', 100, 0 )
    press( browser, 'save' )
    moved = settled( browser )
    show( four )
    assert ready( browser ) == moved != shared
    command( browser, 'reset layout' )
    assert settled( browser ) == shared
    press( browser, 'undo' )
    assert settled( browser ) == moved

def test_saved_reset_follows_shared( browser, site, backend, show ):
    site.configure( 'web.frontend.json.layout', file( desktop={ 'a': { 'x': 10, 'y': 15 } } ) )
    show( four )
    ready( browser )
    drag( browser, 'a', 100, 0 )
    press( browser, 'save' )
    command( browser, 'reset layout' )
    press( browser, 'save' )
    site.configure( 'web.frontend.json.layout', file( desktop={ 'a': { 'x': 20, 'y': 15 } } ) )
    show( four )
    assert ready( browser )['a'][:2] == [ 400, 300 ]

def test_reset_then_changed_is_own( browser, site, backend, show ):
    show( four )
    ready( browser )
    command( browser, 'reset layout' )
    drag( browser, 'a', 200, 300 )
    moved = settled( browser )
    press( browser, 'save' )
    show( four )
    assert ready( browser ) == moved

def test_import_after_reset_is_own( browser, backend, show ):
    show( four )
    ready( browser )
    command( browser, 'reset layout' )
    load_file( browser, file( desktop={ 'a': { 'x': 10, 'y': 15 } } ) )
    press( browser, 'save' )
    show( four )
    assert ready( browser )['a'][:2] == [ 200, 300 ]

def test_exported_file_works_as_shared( browser, site, backend, show ):
    show( four )
    ready( browser )
    drag( browser, 'a', 200, 300 )
    moved = settled( browser )
    name, content = exported( browser )
    browser.eval( '( localStorage.clear(), 1 )' )
    site.configure( name, content )
    show( four )
    assert ready( browser ) == moved

@pytest.mark.parametrize( 'content, expected', [ ( '<html>', 'not json' ), ( '{}', 'not a layout file' ) ] )
def test_bad_shared_default( browser, site, backend, show, content, expected ):
    site.configure( 'web.frontend.json.layout', content )
    show( four )
    ready( browser )
    assert 'shared layout config/web.frontend.json.layout ignored' in notice( browser ) and expected in notice( browser )

def test_named_layouts_do_not_mix_with_shared( browser, site, backend, show ):
    site.configure( 'web.frontend.json.layout', file( desktop={ 'a': { 'x': 10, 'y': 15 } } ) )
    show( four )
    ready( browser )
    drag( browser, 'a', 100, 0 )
    moved = settled( browser )
    save_as( browser, 'x' )
    select( browser, 'default' )
    assert settled( browser )['a'][:2] == [ 200, 300 ]
    select( browser, 'x' )
    assert settled( browser ) == moved

@pytest.mark.parametrize( 'f, expected', [
    ( 'config/a.json', 'config/a.json.layout' ),
    ( 'config/a.json?x=1', 'config/a.json.layout' ),
    ( 'http://elsewhere.org/a.json', None ) ] )
def test_shared_url( browser, site, f, expected ):
    browser.open( site.url( 'cats/icon.svg' ) )
    assert browser.eval( f'import( "{site.url( "cats/js/saved.js" )}" ).then( m => m.shared_url( {json.dumps( f )}, location.href ) )' ) == expected
