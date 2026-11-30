'''button presses'''

from common import *

def test_same_button_is_not_sent_twice_while_pending( browser, backend, show ):
    backend.responses['f'] = { 'body': 'ok', 'delay': 0.5 }
    show( { 'f': text( form=form ) } )
    for _ in range( 3 ): click( browser, 'f', 'submit' )
    browser.wait( f'{output( "f" )} == "ok"' )
    assert count( backend, 'f' ) == 1
    click( browser, 'f', 'submit' )
    until( lambda: count( backend, 'f' ) == 2 )

def test_stop_is_not_blocked_by_pending_start( browser, backend, show ):
    backend.responses['f'] = { 'body': 'ok', 'delay': 2 }
    show( { 'f': text( form={ 'fields': { 'x': 1 }, 'buttons': { 'names': [ 'start', 'stop' ] } } ) } )
    click( browser, 'f', 'start' )
    until( lambda: count( backend, 'f' ) == 1 )
    click( browser, 'f', 'stop' )
    until( lambda: count( backend, 'f' ) == 2, 1 )

def test_command_error( browser, backend, show ):
    backend.responses['f'] = { 'status': 500, 'reason': 'oops' }
    show( { 'f': text( form=form ) } )
    click( browser, 'f', 'submit' )
    assert browser.wait( f'{message( "f" )}.includes( "error" ) && {message( "f" )}' ) == 'error: oops'
    backend.responses['f'] = 'fine\n'
    click( browser, 'f', 'submit' )
    browser.wait( f'{output( "f" )} == "fine" && {message( "f" )} == ""' )
    assert not browser.eval( f'{panel( "f" )}.classList.contains( "failed" )' )

def test_no_reply( browser, site, show ):
    show( { 'f': text( form=form ) }, host=f'127.0.0.1:{driver.free_port()}' )
    click( browser, 'f', 'submit' )
    browser.wait( f'{message( "f" )}.includes( "no reply, command may have run" )' )

def test_command_is_not_resent_by_page( browser, backend, show ):
    backend.responses['f'] = { 'status': 503 }
    show( { 'f': text( form=form ) } )
    click( browser, 'f', 'submit' )
    browser.wait( f'{message( "f" )}.includes( "error" )' )
    time.sleep( 0.5 )
    assert count( backend, 'f' ) == 1
