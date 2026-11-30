'''start_stop'''

from common import *
from common_layouts import window

def enabled( browser, caption ): return not browser.eval( f'{button( "f", caption )}.disabled' )

def test_start_stop_stop_is_enabled_after_clear( browser, backend, show ): # the old frontend disabled stop, too
    show( { 'f': { 'type': 'start_stop', 'form': { 'fields': { 'x': 'a' } } } } )
    click( browser, 'f', 'clear' )
    assert enabled( browser, 'stop' ) and not enabled( browser, 'start' )

@pytest.mark.parametrize( 'reply, expected', [ ( { 'status': 500, 'reason': 'oops' }, 'error: oops' ), ( drop, 'no reply, command may have run' ), ( 'not json', 'reply is not json' ) ] )
def test_start_stop_command_errors( browser, backend, show, reply, expected ): # used to show nothing
    backend.responses['f'] = reply
    show( { 'f': { 'type': 'start_stop' } } )
    click( browser, 'f', 'start' )
    browser.wait( f'{message( "f" )}.includes( {json.dumps( expected )} )' )
    assert enabled( browser, 'stop' )

def test_start_stop_bad_reply_does_not_stop_polling( browser, backend, show ): # it did
    backend.responses['f'] = 'not json'
    show( { 'f': { 'type': 'start_stop', 'refresh': fast } } )
    browser.wait( error( 'f' ) )
    backend.responses['f'] = json.dumps( { 'status': { 'code': 0, 'message': 'fine' } } )
    browser.wait( f'{message( "f" )} == "fine" && {error( "f" )} == ""' )

def test_start_stop_stop_is_not_blocked_by_pending_start( browser, backend, show ):
    backend.responses['f'] = { 'body': '{}', 'delay': 2 }
    show( { 'f': { 'type': 'start_stop' } } )
    for _ in range( 2 ): click( browser, 'f', 'start' )
    click( browser, 'f', 'stop' )
    until( lambda: count( backend, 'f' ) == 2, 1 )
    time.sleep( 0.2 )
    assert [ 'command=start' in r for r in sorted( backend.requests, key=lambda r: 'stop' in r ) ] == [ True, False ]
