'''drag and drop, resize, save, reset'''

from common_layouts import *

def test_default_layout( browser, backend, show ):
    show( four )
    b = ready( browser )
    assert overlapping( b ) == []
    assert b['a'][:2] == [ 0, 0 ] and b['a'][1] == b['b'][1] == b['c'][1] and b['a'][0] < b['b'][0] < b['c'][0]

@pytest.mark.parametrize( 'selector', [ 'h2', '.grip' ] )
@pytest.mark.parametrize( 'dx, dy', [ ( 200, 300 ), ( 0, 400 ), ( 333, 111 ), ( 5, 207 ) ] )
def test_stays_where_dropped( browser, backend, show, dx, dy, selector ):
    show( four )
    before = ready( browser )
    drag( browser, 'a', dx, dy, selector )
    after = settled( browser )
    assert overlapping( after ) == []
    for i, d in enumerate( ( dx, dy ) ): assert abs( after['a'][i] - before['a'][i] - d ) <= 10 # nearest cell
    assert after['a'][0] % 20 == after['a'][1] % 20 == 0
    if dy > 150: assert all( after[f] == before[f] for f in 'bc' ) # the others stay, gap stays

def test_drop_on_another_panel_pushes_it_down( browser, backend, show ):
    show( four )
    before = ready( browser )
    drag( browser, 'a', before['b'][0] - before['a'][0], 0 )
    after = settled( browser )
    assert after['a'][:2] == before['b'][:2]
    assert after['b'][0] == before['b'][0] and after['b'][1] >= after['a'][1] + after['a'][3]
    assert after['c'] == before['c'] and overlapping( after ) == []

def test_preview_and_escape( browser, backend, show ):
    show( four )
    before = ready( browser )
    end = drag( browser, 'a', 300, 300, drop=False )
    browser.wait( '!!document.querySelector( ".placeholder" )' )
    browser.key( 'Escape' )
    browser.wait( '!document.querySelector( ".placeholder" )' )
    browser.drop( end )
    assert settled( browser ) == before
    assert browser.eval( 'document.getElementById( "save" ).hidden' )

def test_click_does_not_move( browser, backend, show ):
    show( four )
    before = ready( browser )
    drag( browser, 'a', 2, 2 )
    assert settled( browser ) == before and browser.eval( 'document.getElementById( "save" ).hidden' )

def test_buttons_and_content_do_not_drag( browser, backend, show ):
    show( four )
    before = ready( browser )
    for selector in ( '.refresh', '.output' ):
        drag( browser, 'a', 200, 200, selector )
        assert settled( browser ) == before

def test_drag_outside_is_clamped( browser, backend, show ):
    show( four )
    ready( browser )
    x, y = handle( browser, 'b' ); drag( browser, 'b', 2 - x, 2 - y ); b = settled( browser )
    assert b['b'][:2] == [ 0, 0 ] and overlapping( b ) == []
    x, y = handle( browser, 'b' ); drag( browser, 'b', 1190 - x, 300 ); b = settled( browser )
    assert b['b'][0] + b['b'][2] <= 1200 and overlapping( b ) == []

def test_grown_panel_pushes_only_for_now( browser, backend, show ):
    feeds = { 'a': text( refresh=fast ), 'b': text() }
    show( feeds )
    ready( browser, feeds )
    drag( browser, 'b', -300, 160 )
    before = settled( browser )
    backend.responses['a'] = 'x\n' * 30
    browser.wait( f'{panel( "a" )}.offsetHeight > 400' )
    grown = settled( browser )
    assert grown['b'][1] > before['b'][1] and overlapping( grown ) == []
    backend.responses['a'] = 'ok\n'
    browser.wait( f'{panel( "a" )}.offsetHeight < 400' )
    assert settled( browser ) == before

def test_hidden_panel_returns_to_its_place( browser, backend, show ):
    show( four )
    ready( browser )
    drag( browser, 'a', 200, 300 )
    before = settled( browser )
    click( browser, 'a', '×' )
    assert 'a' not in settled( browser )
    command( browser, 'show' )
    assert settled( browser ) == before

def test_arrow_keys( browser, backend, show ):
    show( four )
    ready( browser )
    drag( browser, 'a', 200, 300 )
    before = settled( browser )
    browser.eval( f'( {panel( "a" )}.querySelector( ".grip" ).focus(), 1 )' )
    for key in ( 'ArrowRight', 'ArrowRight', 'ArrowDown', 'ArrowLeft', 'ArrowUp', 'ArrowUp' ): browser.key( key )
    after = settled( browser )
    assert after['a'][:2] == [ before['a'][0] + 20, before['a'][1] - 20 ]

def test_save( browser, backend, show ):
    show( four )
    ready( browser )
    drag( browser, 'a', 200, 300 )
    moved = settled( browser )
    assert shown( browser, 'save' )
    press( browser, 'save' )
    assert not shown( browser, 'save' )
    show( four )
    assert ready( browser ) == moved

def test_unsaved_is_not_kept( browser, backend, show ):
    show( four )
    before = ready( browser )
    drag( browser, 'a', 200, 300 )
    show( four )
    assert ready( browser ) == before

def test_autosave( browser, backend, show ):
    show( four )
    ready( browser )
    setting( browser, None, 'autosave layout', True )
    drag( browser, 'a', 200, 300 )
    moved = settled( browser )
    assert not shown( browser, 'save' )
    show( four )
    assert ready( browser ) == moved

def test_reset_and_undo( browser, backend, show ):
    show( four )
    before = ready( browser )
    drag( browser, 'a', 200, 300 )
    moved = settled( browser )
    press( browser, 'save' )
    command( browser, 'reset layout' )
    assert settled( browser ) == before and shown( browser, 'undo' )
    press( browser, 'undo' )
    assert settled( browser ) == moved
    command( browser, 'reset layout' )
    show( four ) # reset was not saved
    assert ready( browser ) == moved

def test_autosave_does_not_save_reset( browser, backend, show ):
    show( four )
    ready( browser )
    setting( browser, None, 'autosave layout', True )
    drag( browser, 'a', 200, 300 )
    moved = settled( browser )
    command( browser, 'reset layout' )
    show( four )
    assert ready( browser ) == moved

def test_layout_survives_config_changes( browser, backend, show ):
    show( four )
    ready( browser )
    drag( browser, 'a', 200, 300 )
    moved = settled( browser )
    press( browser, 'save' )
    feeds = { 'new': text(), **{ f: text() for f in 'abc' } }
    show( feeds )
    b = ready( browser, feeds )
    assert all( b[f] == moved[f] for f in 'abc' )
    assert b['new'][1] >= max( b[f][1] + b[f][3] for f in 'abc' )
    show( four )
    assert ready( browser ) == moved # settings of removed feed are kept

def test_layout_is_per_config( browser, site, backend, show ):
    show( four )
    before = ready( browser )
    drag( browser, 'a', 200, 300 )
    press( browser, 'save' )
    site.configure( 'b.json', { 'host': f'127.0.0.1:{backend.port}', 'feeds': four } )
    browser.open( site.url( 'cats.html?config=config/b.json' ) )
    assert ready( browser ) == before

def test_narrower_window_loses_nothing( browser, backend, show ):
    show( four )
    b = ready( browser )
    drag( browser, 'a', 700, 300 )
    moved = settled( browser )
    browser.resize( 800, 900 )
    narrow = settled( browser )
    assert narrow['a'][0] + narrow['a'][2] <= 800 and overlapping( narrow ) == []
    browser.resize( 1200, 900 )
    assert settled( browser ) == moved

def test_error_panel_can_be_moved( browser, backend, show ):
    show( { 'bad': { 'type': 'nonsense' } } )
    before = settled( browser )
    drag( browser, 'bad', 200, 200 )
    assert settled( browser )['bad'][:2] == [ 200, 200 ]

def test_phone( browser, backend, show ):
    show( four )
    browser.resize( 400, 800 )
    b = ready( browser )
    assert sorted( b, key=lambda f: b[f][1] ) == [ 'a', 'b', 'c', 'd' ] and len( { v[0] for v in b.values() } ) == 1
    drag( browser, 'a', 0, b['c'][1] - b['a'][1] + 20, '.grip' )
    b = settled( browser )
    assert sorted( b, key=lambda f: b[f][1] ) == [ 'b', 'c', 'a', 'd' ] and overlapping( b ) == []
    press( browser, 'save' )
    browser.resize( 1200, 900 )
    show( four )
    browser.resize( 1200, 900 )
    b = ready( browser )
    assert b['a'][:2] == [ 0, 0 ] # desktop has its own layout
    browser.resize( 400, 800 )
    b = settled( browser )
    assert sorted( b, key=lambda f: b[f][1] ) == [ 'b', 'c', 'a', 'd' ]

def test_resize_is_saved( browser, backend, show ):
    backend.responses['f'] = svg_reply
    show( { 'f': {} } )
    browser.wait( has( 'f', 'img' ) )
    x, y = browser.eval( f'( r => [ r.right - 4, r.bottom - 4 ] )( {panel( "f" )}.querySelector( ".frame" ).getBoundingClientRect() )' )
    browser.drag( [ ( x, y ), ( x + 30, y ), ( x + 100, y ) ] )
    width = browser.eval( f'{panel( "f" )}.querySelector( ".frame" ).offsetWidth' )
    assert abs( width - 500 ) < 10
    assert shown( browser, 'save' )
    press( browser, 'save' )
    show( { 'f': {} } )
    browser.wait( f'{panel( "f" )}.querySelector( ".frame" ).offsetWidth == {width}' )
    browser.wait( f'Math.abs( {panel( "f" )}.querySelector( "img" ).offsetHeight - {width} * 0.75 ) <= 1' )

@pytest.mark.parametrize( 'seed', range( 5 ) )
def test_arrange_never_overlaps( browser, site, seed ):
    import random
    r = random.Random( seed )
    items = [ { 'id': str( i ), 'w': r.randint( 1, 12 ), 'h': r.randint( 1, 9 ), **( { 'x': r.randint( -3, 40 ), 'y': r.randint( -3, 30 ) } if r.random() < 0.7 else {} ) } for i in range( 30 ) ]
    result = module( browser, site, 'layout.js', f'm.arrange( {json.dumps( items )}, 30, "3" )' )
    assert len( result ) == 30
    assert overlapping( { b['id']: [ b['x'], b['y'], b['w'], b['h'] ] for b in result } ) == []
    assert all( b['x'] >= 0 and b['x'] + b['w'] <= 30 and b['y'] >= 0 for b in result )
    if 'x' in items[3]: assert next( b for b in result if b['id'] == '3' )['y'] == max( 0, items[3]['y'] ) # nothing moves the dragged one
