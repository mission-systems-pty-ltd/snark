'''named layouts'''

from common_layouts import *

def test_layout_saved_before_names( browser, backend, show ): # by the previous version
    store( browser, { 'desktop': { 'a': { 'x': 10, 'y': 15 } }, 'phone': {} }, legacy_key )
    show( four )
    assert ready( browser )['a'][:2] == [ 200, 300 ]
    setting( browser, 'a', 'view', 'compact' )
    press( browser, 'save' )
    show( four )
    assert settled( browser )['a'][:2] == [ 200, 300 ] and settings_of( browser, 'a' )[0] == 'compact'

def test_no_selector_if_only_one( browser, backend, show ):
    show( four )
    ready( browser )
    assert notice( browser ) == '' # no shared layout is fine
    assert browser.eval( 'document.getElementById( "layout" ).offsetWidth' ) == 0
    assert not available( browser, 'rename layout' ) and not available( browser, 'delete layout' )
    save_as( browser, 'x' )
    assert browser.eval( 'document.getElementById( "layout" ).offsetWidth' ) > 0
    assert available( browser, 'rename layout' ) and available( browser, 'delete layout' )

def test_save_as_and_select( browser, backend, show ):
    show( four )
    before = ready( browser )
    drag( browser, 'a', 200, 300 )
    setting( browser, 'b', 'view', 'compact' )
    moved = settled( browser )
    save_as( browser, 'driving' )
    assert names( browser ) == [ 'default', 'driving' ] and current( browser ) == 'driving' and not shown( browser, 'save' )
    select( browser, 'default' )
    assert settled( browser ) == before and settings_of( browser, 'b' )[0] == 'show' # the original is as it was
    show( four )
    assert ready( browser, 'acd' ) == before and current( browser ) == 'default'
    select( browser, 'driving' )
    assert settled( browser ) == moved and settings_of( browser, 'b' )[0] == 'compact'
    show( four )
    assert settled( browser ) == moved and current( browser ) == 'driving' # last selected

def test_saved_layouts_are_independent( browser, backend, show ):
    show( four )
    ready( browser )
    drag( browser, 'a', 200, 300 )
    save_as( browser, 'x' )
    x = settled( browser )
    drag( browser, 'a', 0, 200 )
    save_as( browser, 'y' )
    y = settled( browser )
    setting( browser, 'b', 'view', 'compact' )
    press( browser, 'save' )
    select( browser, 'x' )
    assert settled( browser ) == x and x != y
    assert settings_of( browser, 'b' )[0] == 'show'

@pytest.mark.parametrize( 'choice, where', [ ( 'save', 'x' ), ( 'discard', 'x' ), ( 'cancel', 'default' ) ] )
def test_unsaved_changes_on_select( browser, backend, show, choice, where ):
    show( four )
    ready( browser )
    save_as( browser, 'x' )
    select( browser, 'default' )
    drag( browser, 'a', 200, 300 )
    moved = settled( browser )
    select( browser, 'x' )
    answer( browser, choice ); closed( browser )
    assert current( browser ) == where and shown( browser, 'save' ) == ( choice == 'cancel' )
    if choice == 'cancel': assert settled( browser ) == moved; return
    select( browser, 'default' )
    assert ( settled( browser ) == moved ) == ( choice == 'save' )

@pytest.mark.parametrize( 'choice', [ 'discard', 'cancel' ] )
def test_unsaved_changes_on_config_change( browser, site, backend, show, choice ):
    site.configure( 'b.json', { 'host': f'127.0.0.1:{backend.port}', 'feeds': { 'other': text() } } )
    show( four )
    ready( browser )
    drag( browser, 'a', 200, 300 )
    browser.eval( '( s => { s.value = "config/b.json"; s.dispatchEvent( new Event( "change" ) ); return 1; } )( document.getElementById( "config" ) )' )
    answer( browser, choice ); closed( browser )
    if choice == 'cancel': assert browser.eval( 'document.getElementById( "config" ).value' ) == 'config/web.frontend.json' and 'a' in settled( browser )
    else: browser.wait( f'!!{panel( "other" )}' )

def test_unsaved_dialog_does_not_stop_polling( browser, backend, show ):
    show( { 'a': text( refresh={ 'auto': True, 'interval': 0.1 } ) } )
    command( browser, 'save layout as' )
    browser.wait( '!!document.querySelector( "dialog.ask[open]" )' )
    backend.requests.clear()
    until( lambda: count( backend, 'a' ) > 3 )
    answer( browser, 'cancel' ); closed( browser )
    assert names( browser ) == [ 'default' ]

def test_bad_names( browser, backend, show ):
    show( four )
    save_as( browser, 'x' )
    command( browser, 'save layout as' )
    for name in ( '', '   ', 'x', ' x ', 'default' ):
        answer( browser, 'save', name )
        assert browser.eval( 'document.querySelector( "dialog.ask .error" ).textContent' ) != ''
    answer( browser, 'save', '__proto__' ); closed( browser )
    assert names( browser ) == [ 'default', 'x', '__proto__' ]

def test_rename( browser, backend, show ):
    show( four )
    ready( browser )
    drag( browser, 'a', 200, 300 )
    moved = settled( browser )
    save_as( browser, 'x' )
    command( browser, 'rename layout' ); answer( browser, 'rename', 'y' ); closed( browser )
    assert names( browser ) == [ 'default', 'y' ] and current( browser ) == 'y'
    show( four )
    assert settled( browser ) == moved and current( browser ) == 'y'

def test_rename_keeps_changes_unsaved( browser, backend, show ):
    show( four )
    ready( browser )
    save_as( browser, 'x' )
    saved = settled( browser )
    drag( browser, 'a', 200, 300 )
    command( browser, 'rename layout' ); answer( browser, 'rename', 'y' ); closed( browser )
    assert shown( browser, 'save' )
    show( four )
    assert ready( browser ) == saved

@pytest.mark.parametrize( 'sure', [ True, False ] )
def test_delete( browser, backend, show, sure ):
    show( four )
    ready( browser )
    save_as( browser, 'x' )
    command( browser, 'delete layout' ); answer( browser, 'delete' if sure else 'cancel' ); closed( browser )
    assert names( browser ) == ( [ 'default' ] if sure else [ 'default', 'x' ] )
    show( four )
    assert current( browser ) == ( 'default' if sure else 'x' )

def test_other_tab( browser, backend, show ): # layouts saved by another tab survive, deleted one can be saved again
    show( four )
    ready( browser )
    save_as( browser, 'x' )
    all = stored( browser )
    all['layouts'].append( { 'name': 'other', 'state': {} } )
    store( browser, all )
    drag( browser, 'a', 200, 300 )
    press( browser, 'save' )
    assert [ l['name'] for l in stored( browser )['layouts'] ] == [ 'x', 'other' ] and names( browser ) == [ 'default', 'x', 'other' ]
    all['layouts'] = []
    store( browser, all )
    drag( browser, 'a', 40, 40 )
    assert current( browser ) == 'x'
    press( browser, 'save' )
    assert [ l['name'] for l in stored( browser )['layouts'] ] == [ 'x' ]

def test_saved_last_is_shown_next( browser, backend, show ): # even if another tab has selected something else meanwhile
    show( four )
    ready( browser )
    save_as( browser, 'x' )
    store( browser, { **stored( browser ), 'current': 'default' } )
    drag( browser, 'a', 200, 300 )
    press( browser, 'save' )
    show( four )
    assert current( browser ) == 'x'

def test_names_are_per_config( browser, site, backend, show ):
    show( four )
    save_as( browser, 'x' )
    site.configure( 'b.json', { 'host': f'127.0.0.1:{backend.port}', 'feeds': four } )
    browser.open( site.url( 'cats.html?config=config/b.json' ) )
    ready( browser )
    assert names( browser ) == [ 'default' ] and current( browser ) == 'default'

@pytest.mark.parametrize( 'garbage', [ 'x', [], {}, { 'layouts': 5 }, { 'layouts': [ None, 5, { 'name': 5 } ] }, { 'current': 'gone', 'layouts': [] }, { 'current': 'default', 'layouts': [ { 'name': 'default', 'state': { 'desktop': { 'a': { 'x': 'y' }, 'b': 7 }, 'settings': { 'a': { 'view': 'nonsense' } } } } ] } ] )
def test_garbage_in_storage( browser, backend, show, garbage ):
    store( browser, garbage )
    show( four )
    assert ready( browser )['a'][:2] == [ 0, 0 ]
