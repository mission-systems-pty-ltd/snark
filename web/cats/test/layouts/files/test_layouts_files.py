'''export, import'''

from common_layouts import *

def test_export_import( browser, backend, show ):
    show( four )
    ready( browser )
    drag( browser, 'a', 200, 300 )
    setting( browser, 'b', 'view', 'compact' )
    moved = settled( browser )
    name, content = exported( browser ) # including unsaved
    assert name == 'web.frontend.json.layout'
    show( four )
    before = ready( browser )
    load_file( browser, content )
    assert settled( browser ) == moved and settings_of( browser, 'b' )[0] == 'compact'
    assert notice( browser ) == 'imported x.layout, not saved yet' and shown( browser, 'save' ) and shown( browser, 'undo' )
    assert browser.eval( 'document.getElementById( "undo" ).textContent' ) == 'undo import'
    press( browser, 'undo' )
    assert settled( browser ) == before and settings_of( browser, 'b' )[0] == 'show' and not shown( browser, 'save' )
    load_file( browser, content )
    press( browser, 'save' )
    show( four )
    assert settled( browser ) == moved

def test_export_named( browser, backend, show ):
    show( four )
    save_as( browser, 'night / rain' )
    name, content = exported( browser )
    assert name == 'web.frontend.json.night-rain.layout' and json.loads( content )['name'] == 'night / rain'

def test_import_is_not_autosaved( browser, backend, show ):
    show( four )
    before = ready( browser )
    setting( browser, None, 'autosave layout', True )
    load_file( browser, file( desktop={ 'a': { 'x': 10, 'y': 15 } } ) )
    assert settled( browser )['a'][:2] == [ 200, 300 ]
    show( four )
    assert ready( browser ) == before

def test_import_reports( browser, backend, show ):
    show( feeds )
    load_file( browser, file( config='config/other.json', desktop={ 'gone': { 'x': 1, 'y': 1 } }, settings={ 'lost': { 'view': { 'value': 'hide', 'base': 'show' } }, 'a': { 'interval': { 'value': 5, 'base': 7 } } } ) )
    n = notice( browser )
    assert 'exported from config/other.json' in n and 'not in this config: gone, lost' in n and 'since they are different in config/web.frontend.json: a' in n
    assert settings_of( browser, 'a' ) == [ 'show', True, 50 ]

@pytest.mark.parametrize( 'content, expected', [
    ( 'abc', 'not json' ),
    ( '', 'not json' ),
    ( 'null', 'not a layout file' ),
    ( '{ "feeds": {} }', 'not a layout file' ),
    ( file( version=2 ), 'expected layout version 1, got: 2' ) ] )
def test_import_errors( browser, backend, show, content, expected ):
    show( four )
    before = ready( browser )
    load_file( browser, content )
    assert 'x.layout not imported' in notice( browser ) and expected in notice( browser )
    assert settled( browser )['a'][0] == before['a'][0] and not shown( browser, 'save' )

@pytest.mark.parametrize( 'bad', [
    { 'desktop': { 'a': { 'x': 'y', 'y': 1 }, 'b': { 'x': -5, 'y': 2 }, 'c': None, 'd': { 'x': 1e300, 'y': 0 } } },
    { 'desktop': [ 1 ], 'phone': 'x', 'settings': None },
    { 'settings': { 'a': { 'view': { 'value': 'nonsense', 'base': 'show' }, 'auto': { 'value': 'yes', 'base': True }, 'interval': { 'value': -1, 'base': 50 } } } },
    { 'settings': { 'a': { 'interval': 5, 'url': { 'value': 'http://example.com', 'base': '' } } } } ] )
def test_import_nonsense( browser, backend, show, bad ): # dropped, the rest of the page is not affected
    f = { n: text( refresh=slow ) for n in 'abcd' }
    show( f )
    before = ready( browser, f )
    load_file( browser, file( **bad ) )
    browser.eval( '( document.querySelector( "#notice button" ).click(), 1 )' )
    assert settled( browser ) == before and settings_of( browser, 'a' ) == [ 'show', True, 50 ]
    press( browser, 'save' )
    s = stored( browser )['layouts'][0]['state']
    assert s == { 'desktop': {}, 'phone': {}, 'settings': {} }

def test_settings_of_absent_feeds_are_kept( browser, backend, show ):
    show( feeds )
    setting( browser, 'b', 'view', 'compact' )
    press( browser, 'save' )
    show( { 'a': feeds['a'] } )
    setting( browser, 'a', 'view', 'compact' )
    press( browser, 'save' )
    show( feeds )
    assert settings_of( browser, 'b' )[0] == 'compact'
