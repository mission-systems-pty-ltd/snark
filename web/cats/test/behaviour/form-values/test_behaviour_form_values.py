'''remembered form values'''

from common_layouts import *

fields = { 'f': text( form={ 'fields': { 's': 'a', 'n': 5, 'c': True, 'd': [ 'x', 'y', 'z' ] }, 'dropdowns': [ 'd' ], 'buttons': { 'show': True } } ) }
typed = { 's': 'typed', 'n': '7', 'c': False, 'd': 'z' }
initial = { 's': 'a', 'n': '5', 'c': True, 'd': 'x' }

def enter( browser, values, path='f' ):
    for name, v in values.items(): browser.eval( f'( e => {{ e.{"checked" if isinstance( v, bool ) else "value"} = {json.dumps( v )}; e.dispatchEvent( new Event( "input", {{ bubbles: true }} ) ); return 1; }} )( {panel( path )}.querySelector( "[name={name}]" ) )' )

def values( browser, path='f' ): return browser.eval( f'Object.fromEntries( [ ...{panel( path )}.querySelectorAll( "[name]" ) ].map( e => [ e.name, e.type == "checkbox" ? e.checked : e.value ] ) )' )

def marked( browser ): return browser.eval( f'[ ...{panel( "f" )}.querySelectorAll( ".remembered" ) ].map( e => e.name )' )

remember = 'remember form values in this browser'

def test_values_are_not_remembered_by_default( browser, backend, show ):
    show( fields )
    enter( browser, typed )
    assert not shown( browser, 'save' )
    assert 'typed' not in browser.eval( 'JSON.stringify( localStorage )' )
    show( fields )
    assert values( browser ) == initial
    assert 'typed' not in browser.eval( 'JSON.stringify( localStorage )' )

def test_values_are_remembered( browser, backend, show ):
    show( fields )
    setting( browser, None, remember, True )
    enter( browser, typed )
    show( fields )
    assert values( browser ) == typed and marked( browser ) == list( typed )
    assert count( backend, 'f' ) == 0 # restoring sends nothing
    click( browser, 'f', 'submit' )
    until( lambda: count( backend, 'f' ) == 1 )
    assert 's=typed&n=7&d=z' in backend.requests[-1]

def test_marks_go_once_edited( browser, backend, show ):
    show( fields )
    setting( browser, None, remember, True )
    enter( browser, { 's': 'typed', 'n': '7' } )
    show( fields )
    note = f'{panel( "f" )}.querySelector( ".note" )?.textContent'
    assert browser.eval( note ) == 'marked values: remembered from before'
    enter( browser, { 's': 'new' } )
    assert marked( browser ) == [ 'n' ]
    enter( browser, { 'n': '8' } )
    assert marked( browser ) == [] and browser.eval( f'!{panel( "f" )}.querySelector( ".note" )' )

def test_values_frontend_json_wins( browser, backend, show ):
    show( fields )
    setting( browser, None, remember, True )
    enter( browser, typed )
    f = json.loads( json.dumps( fields ) )
    f['f']['form']['fields'].update( s='b', d=[ 'x', 'z' ] )
    show( f )
    assert values( browser ) == { **typed, 's': 'b', 'd': 'x' }

def test_values_clear( browser, backend, show ): # what was cleared does not come back
    show( fields )
    setting( browser, None, remember, True )
    enter( browser, typed )
    click( browser, 'f', 'clear' )
    cleared = values( browser )
    assert cleared == { 's': '', 'n': '7', 'c': False, 'd': 'x' }
    show( fields )
    assert values( browser ) == cleared

def test_values_forgotten_when_off( browser, backend, show ):
    show( fields )
    setting( browser, None, remember, True )
    enter( browser, typed )
    setting( browser, None, remember, False )
    assert 'typed' not in browser.eval( 'JSON.stringify( localStorage )' )
    show( fields )
    assert values( browser ) == initial

def test_values_are_not_exported_or_in_layouts( browser, backend, show ):
    show( fields )
    setting( browser, None, remember, True )
    enter( browser, typed )
    press( browser, 'save' )
    save_as( browser, 'x' )
    assert 'typed' not in exported( browser )[1] and 'typed' not in json.dumps( stored( browser ) )
    select( browser, 'default' )
    command( browser, 'reset layout' )
    assert values( browser ) == typed # layouts never touch what is typed

def test_values_reply_is_not_remembered( browser, backend, show ): # filled by query, not by user
    f = { 'f': text( form={ 'fields': { 's': 'a' }, 'buttons': { 'show': [ 'query' ] } } ) }
    backend.responses['f'] = 's=from-backend'
    show( f )
    setting( browser, None, remember, True )
    enter( browser, { 's': 'typed' } )
    show( f )
    click( browser, 'f', 'query' )
    browser.wait( f'{panel( "f" )}.querySelector( "[name=s]" ).value == "from-backend"' )
    assert marked( browser ) == []
    show( f )
    assert values( browser ) == { 's': 'typed' }

def test_values_are_restored_before_first_poll( browser, backend, show ):
    f = { 'f': text( form={ 'fields': { 's': 'a' } }, refresh={ 'auto': True, 'interval': 50, 'allow_input': True } ) }
    show( f )
    setting( browser, None, remember, True )
    enter( browser, { 's': 'typed' } )
    backend.requests.clear()
    show( f )
    until( lambda: count( backend, 'f' ) > 0 )
    time.sleep( 0.2 )
    assert len( backend.requests ) == 1 and 's=typed' in backend.requests[0]

def test_values_start_stop( browser, backend, show ):
    f = { 'f': { 'type': 'start_stop', 'form': { 'fields': { 's': 'a' } } } }
    show( f )
    setting( browser, None, remember, True )
    enter( browser, { 's': 'typed' } )
    show( f )
    assert values( browser ) == { 's': 'typed' }
