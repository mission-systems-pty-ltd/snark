'''
compatibility cases: frontend config, backend responses, and user actions

expected.json is recorded from the old frontend (web/feeds) by ./record; test_compatibility.py replays the cases on cats

actions: ( 'click', feed, caption ), ( 'set', feed, field, value ), ( 'refresh', feed ), ( 'auto', feed ), ( 'enter', feed, field )
'''

import json

form = lambda fields, buttons=None, **kwargs: { 'fields': fields, **( {} if buttons is None else { 'buttons': buttons } ), **kwargs }

mixed = { 'some_field': 5, 'a-field': 'hello world', 'my-checkbox': True, 'off': False, 'empty': '', 'zero': 0, 'x': 1.5 }

def text( f=None, **kwargs ): return { 'type': 'text', **( {} if f is None else { 'form': f } ), **kwargs }

def one( feed, responses='ok\n', actions=(), **kwargs ): return { 'frontend': { 'host': 'HOST', 'feeds': { 'f': feed }, **kwargs }, 'responses': { 'f': responses }, 'actions': list( actions ) }

def typed( kind, observe, options=None, responses='ok\n', actions=(), key=None, **kwargs ): # observe: what else to compare, see extras
    return { **one( { 'type': kind, **( {} if options is None else { key or kind: options } ), **kwargs }, responses, actions ), 'observe': observe }

def table( kind, options=None, responses='1,2,3\n', actions=(), **kwargs ): return typed( kind, 'table', options, responses, actions, key='csv', **kwargs )

def graph( options=None, responses='5\n', actions=(), **kwargs ): return typed( 'graph', 'graph', { 'units': '', **( options or {} ) }, responses, actions, **kwargs )

def start_stop( reply, actions=(), f=None, **kwargs ): return typed( 'start_stop', 'start_stop', None, reply, actions, **( {} if f is None else { 'form': f } ), **kwargs )

def reply( code=0, message=None, **kwargs ): return json.dumps( { 'status': { 'code': code, **( {} if message is None else { 'message': message } ) }, **kwargs } )

svg = { 'body': '<svg xmlns="http://www.w3.org/2000/svg" width="400" height="300"><rect width="400" height="300" fill="gray"/></svg>', 'type': 'image/svg+xml' }

slow = { 'interval': 60, 'auto': True } # auto, but no second poll during the test

cases = {
    # text output
    'text': one( text() ),
    'text-empty': one( text(), '' ),
    'text-multiline': one( text(), 'a\nb\n\n' ),
    'text-html': one( text(), "<a href=http://example.com target=_blank>smh</a> & <b>bold</b>\n" ),
    'text-unicode': one( text(), 'é 漢  \n' ),
    'text-style': one( text( style='font-size:40px;color:yellow' ) ),
    'text-show-items-0': one( text( text={ 'show_items': 0 } ) ),
    'text-show-items-2': one( text( text={ 'show_items': 2 } ), 'x\n', [ ( 'refresh', 'f' ), ( 'refresh', 'f' ) ] ),
    'text-failure': one( text(), { 'status': 500, 'reason': 'oops' } ),
    'text-failure-no-alert': one( text( alert=False ), { 'status': 500, 'reason': 'oops' } ),
    'text-empty-no-alert': one( text( alert=False ), '' ),
    'text-auto': one( text( refresh=slow ) ),
    'text-auto-on-off': one( text( refresh={ 'interval': 60, 'auto': False } ), 'ok\n', [ ( 'auto', 'f' ), ( 'auto', 'f' ), ( 'refresh', 'f' ) ] ),
    'text-url': one( text( url='HOST/elsewhere/x' ) ),
    'text-url-with-query': one( text( url='HOST/elsewhere?a=1' ) ),
    # fields without buttons
    'fields': one( text( form( mixed ) ) ),
    'fields-edited': one( text( form( mixed ) ), 'ok\n', [ ( 'set', 'f', 'a-field', 'a b&c=d/é+%' ), ( 'set', 'f', 'off', True ), ( 'set', 'f', 'my-checkbox', False ), ( 'refresh', 'f' ) ] ),
    'fields-auto-readonly': one( text( form( mixed ), refresh=slow ) ),
    'fields-auto-allow-input': one( text( form( mixed ), refresh={ **slow, 'allow_input': True } ) ),
    'fields-nested': one( text( form( { 'a': { 'b': 1, 'c': { 'd': 'x' } }, 'list': [ 'p', 'q', { 'r': 2 } ], 'n': None } ) ) ),
    'fields-odd-names': one( text( form( { 'a b': 1, 'a&b': '=', '10': 'ten', '2': 'two' } ) ) ),
    'buttons-show-false': one( text( form( mixed, { 'show': False } ) ) ),
    # dropdowns
    'dropdown-flattened': one( text( form( { 'choice': [ 'option-a', 'option-b' ] } ) ) ),
    'dropdown': one( text( form( { 'choice': [ 'option-a', 'option-b', 3 ] }, dropdowns=[ 'choice' ] ) ) ),
    'dropdown-nested': one( text( form( { 'a': { 'choice': [ 'x', 'y' ] } }, dropdowns=[ 'a/choice' ] ) ) ),
    'dropdown-changed': one( text( form( { 'choice': [ 'option-a', 'option-b' ] }, { 'show': True }, dropdowns=[ 'choice' ] ) ), 'ok\n', [ ( 'set', 'f', 'choice', 'option-b' ), ( 'click', 'f', 'submit' ), ( 'click', 'f', 'clear' ) ] ),
    'dropdown-empty': one( text( form( { 'choice': [], 'x': 1 }, dropdowns=[ 'choice' ] ) ) ),
    'dropdown-auto': one( text( form( { 'choice': [ 'x', 'y' ] }, dropdowns=[ 'choice' ] ), refresh=slow ) ),
    # default buttons
    'submit': one( text( form( mixed, { 'show': True } ) ), 'a=1\nb=2\n', [ ( 'click', 'f', 'submit' ), ( 'click', 'f', 'submit' ) ] ),
    'submit-show-string': one( text( form( mixed, { 'show': 'true' } ) ), 'ok\n', [ ( 'click', 'f', 'submit' ) ] ),
    'submit-label': one( text( form( mixed, { 'show': True } ), ok_label='Go now' ), 'ok\n', [ ( 'click', 'f', 'go now' ) ] ),
    'submit-empty-reply': one( text( form( mixed, { 'show': True } ) ), '', [ ( 'click', 'f', 'submit' ) ] ),
    'submit-failure': one( text( form( mixed, { 'show': True } ) ), { 'status': 500, 'reason': 'oops' }, [ ( 'click', 'f', 'submit' ) ] ),
    'submit-refresh-does-nothing': one( text( form( mixed, { 'show': True } ) ), 'ok\n', [ ( 'refresh', 'f' ) ] ),
    'submit-auto': one( text( form( mixed, { 'show': True } ), refresh={ **slow, 'allow_input': True } ), 'ok\n', [ ( 'click', 'f', 'submit' ), ( 'refresh', 'f' ) ] ),
    'submit-url-with-query': one( text( form( { 'x': 1 }, { 'show': True } ), url='HOST/elsewhere?a=1' ), 'ok\n', [ ( 'click', 'f', 'submit' ) ] ),
    'clear': one( text( form( mixed, { 'show': True } ) ), 'ok\n', [ ( 'click', 'f', 'clear' ), ( 'set', 'f', 'a-field', 'x' ), ( 'click', 'f', 'submit' ) ] ),
    'no-fields-with-buttons': one( text( { 'buttons': { 'show': True } } ) ),
    'empty-form': one( text( {} ) ),
    # listed buttons
    'names': one( text( form( mixed, { 'names': [ 'Start', 'Restart', 'Stop' ] } ) ), 'ok\n', [ ( 'click', 'f', 'restart' ), ( 'click', 'f', 'stop' ) ] ),
    'names-in-show': one( text( form( mixed, { 'show': [ 'ok', 'query', 'clear' ] } ) ), 'a-field=new value=1\nsome_field=7\nunknown=1\n\n', [ ( 'click', 'f', 'ok' ), ( 'click', 'f', 'query' ), ( 'click', 'f', 'ok' ) ] ),
    'names-without-clear': one( text( form( { 'x': 1 }, { 'names': [ 'ok' ] } ) ), 'ok\n', [ ( 'click', 'f', 'ok' ) ] ),
    'names-odd': one( text( form( { 'x': 1 }, { 'names': [ 'do it', 'a&b' ] } ) ), 'ok\n', [ ( 'click', 'f', 'do it' ), ( 'click', 'f', 'a&b' ) ] ),
    'names-empty': one( text( form( { 'x': 1 }, { 'names': [], 'show': True } ) ), 'ok\n', [ ( 'click', 'f', 'submit' ) ] ),
    'query-checkbox': one( text( form( { 'flag': True, 'x': 'a' }, { 'names': [ 'query', 'go' ] } ) ), 'flag=false\nx=\n', [ ( 'click', 'f', 'query' ), ( 'click', 'f', 'go' ) ] ),
    'wiki-log-time': one( text( form( { 'path': '/log/time.log', 'comment': 'abc', 'reset': 0 }, { 'show': True } ), height=300 ), 'ok\n', [ ( 'click', 'f', 'submit' ) ] ),
    # enter key
    'enter-default-buttons': one( text( form( { 'x': 'a', 'y': 'b' }, { 'show': True } ) ), 'ok\n', [ ( 'enter', 'f', 'x' ) ] ),
    'enter-listed-buttons': one( text( form( { 'x': 'a', 'y': 'b' }, { 'names': [ 'clear', 'go', 'stop' ] } ) ), 'ok\n', [ ( 'enter', 'f', 'y' ) ] ),
    'enter-after-clear': one( text( form( { 'x': 'a', 'y': 'b' }, { 'show': True } ) ), 'ok\n', [ ( 'click', 'f', 'clear' ), ( 'enter', 'f', 'x' ) ] ),
    'enter-no-buttons': one( text( form( { 'x': 'a' } ), alert=False ), 'ok\n', [ ( 'enter', 'f', 'x' ) ] ),
    # several feeds, arrays, hosts
    'several': { 'frontend': { 'host': 'HOST', 'feeds': { 'a': text(), 'b': text( refresh=slow ) } }, 'responses': { 'a': '1\n', 'b': '2\n' }, 'actions': [ ( 'refresh', 'a' ) ] },
    'arrays': { 'frontend': { 'host': 'HOST', 'feeds': { 'a': [ { 'b': text() }, { 'c': text(), 'd': text() } ] } }, 'responses': {}, 'actions': [] },
    'host-trailing-slash': { 'frontend': { 'host': 'HOST/', 'feeds': { 'f': text() } }, 'responses': {}, 'actions': [] },
    'host-without-scheme': { 'frontend': { 'host': 'BARE', 'feeds': { 'f': text() } }, 'responses': {}, 'actions': [] },
    'host-with-path': { 'frontend': { 'host': 'HOST/my/custom/path', 'feeds': { 'f': text() } }, 'responses': {}, 'actions': [] },
    'host-and-port': { 'frontend': { 'host': '127.0.0.1', 'port': 'PORT', 'feeds': { 'f': text() } }, 'responses': {}, 'actions': [] },
    'port-only': { 'frontend': { 'port': 'PORT', 'feeds': { 'f': text() } }, 'responses': {}, 'actions': [] },
    # csv
    **{ f'{kind}-{name}': table( kind, *args ) for kind in ( 'csv', 'csv-table' ) for name, args in {
        'plain': (),
        'fields': ( { 'fields': 'a,b,c' }, ),
        'rows': ( { 'fields': 'a,b,c' }, '1,2,3\n4,x y,-6.5\n,,\n' ),
        'ragged': ( {}, '1\n2,3\n\n4,5,6' ),
        'limits': ( { 'min': ',2,', 'max': '3,,8' }, '4,1,9\n3,2,8\n-1,x,1e1\n' ),
        'limits-alert': ( { 'min': '2', 'threshold_alert': True }, '1\n' ),
        'limits-no-alert': ( { 'min': '2', 'threshold_alert': True }, '2\n' ),
        'limits-colors': ( { 'min': '2', 'max': '2', 'min_color': 'blue', 'max_color': 'green' }, '1\n3\n' ),
        'limits-alert-ignored': ( { 'min': '2', 'alert': True }, '1\n' ),
        'limits-odd': ( { 'min': 'a,,0', 'max': ' ,1' }, '1,2,-1\n' ),
        'items': ( { 'show_items': 2 }, '1,2\n', [ ( 'refresh', 'f' ), ( 'refresh', 'f' ) ] ),
        'items-0': ( { 'show_items': 0 }, '1,2\n' ),
        'html': ( { 'html': True }, '1,<b>bold</b>\n' ),
        'html-limits': ( { 'html': True, 'min': '2' }, '1,<b>bold</b>\n' ),
        'no-html': ( { 'html': False }, 'a & <b>b</b>,c\n' ),
        'text': ( {}, 'a b,c\n1,2\n' ),
        'empty': ( { 'fields': 'a,b' }, '' ),
        'failure': ( { 'fields': 'a,b' }, { 'status': 500 } ),
    }.items() },
    'csv-form': table( 'csv', {}, '1\n', [ ( 'click', 'f', 'submit' ) ], form=form( { 'x': 1 }, { 'show': True } ) ),
    'csv-fields': table( 'csv-table', {}, '1\n', [ ( 'set', 'f', 'x', 'b' ), ( 'refresh', 'f' ) ], form=form( { 'x': 'a' } ) ),
    'csv-failure-threshold-no-alert': table( 'csv', { 'threshold_alert': True }, { 'status': 500 }, alert=False ),
    'csv-threshold-alert-with-alert-off': table( 'csv', { 'threshold_alert': True, 'min': '5' }, '1\n', alert=False ),
    # graph
    'graph': graph(),
    'graph-units': graph( { 'units': '%' }, '12.5' ),
    'graph-range': graph( { 'min': 10, 'max': 20 }, '5,15,25' ),
    'graph-negative': graph( { 'min': -20, 'max': -10 }, '-15' ),
    'graph-both': graph( { 'min': -10, 'max': 30 }, '-5,0,20' ),
    'graph-thresholds': graph( { 'max': 60, 'thresholds': [ { 'value': 40, 'color': 'orange' }, { 'value': 20, 'color': 'green' }, { 'value': 50, 'color': 'red', 'alert': True }, { 'value': 70, 'color': 'blue' } ] }, '10,30,45' ),
    'graph-exceeded': graph( { 'thresholds': [ { 'value': 4, 'color': 'green' } ] } ),
    'graph-exceeded-no-alert': graph( { 'thresholds': [ { 'value': 4, 'color': 'green' } ] }, alert=False ),
    'graph-series': graph( { 'series': [ { 'color': 'rgb(1, 2, 3)' }, { 'name': 'y' }, { 'color': 'rgb(4, 5, 6)' } ] }, '1,2,3' ),
    'graph-not-a-number': graph( { 'min': -1, 'max': 1 }, 'a,0.5' ),
    'graph-several': graph( {}, '5', [ ( 'refresh', 'f' ), ( 'refresh', 'f' ) ] ),
    'graph-empty': graph( {}, '' ),
    'graph-failure': graph( {}, { 'status': 500 } ),
    # start_stop
    'start-stop-no-form': start_stop( reply() ),
    'start-stop-fields': start_stop( reply(), f=form( { 'path': '/a b', 'n': 1 } ) ),
    'start-stop-start': start_stop( reply( message='started', output='some output' ), [ ( 'click', 'f', 'start' ) ], form( { 'path': '/a b' } ) ),
    'start-stop-start-stop': start_stop( reply(), [ ( 'click', 'f', 'start' ), ( 'click', 'f', 'stop' ), ( 'set', 'f', 'path', 'x' ) ], form( { 'path': 'a' } ) ),
    'start-stop-click-no-form': start_stop( reply(), [ ( 'click', 'f', 'start' ), ( 'click', 'f', 'stop' ) ] ),
    'start-stop-error': start_stop( reply( 1, 'bad' ), [ ( 'click', 'f', 'start' ) ], form( { 'path': 'a' } ) ),
    'start-stop-error-no-message': start_stop( reply( 1 ), [ ( 'click', 'f', 'start' ) ] ),
    'start-stop-no-status': start_stop( '{ "output": "x" }', [ ( 'click', 'f', 'start' ) ] ),
    'start-stop-running': start_stop( reply( running={ 'status': 1 }, fields={ 'path': 'new' }, message='running' ), f=form( { 'path': 'a' } ), refresh=slow ),
    'start-stop-not-running': start_stop( reply( running={ 'status': 0 }, fields={ 'path': 'new' } ), f=form( { 'path': 'a' } ), refresh=slow ),
    'start-stop-poll-error': start_stop( reply( 1, 'bad', running={ 'status': 1 } ), f=form( { 'path': 'a' } ), refresh=slow ),
    'start-stop-poll-empty': start_stop( '', refresh=slow ),
    'start-stop-poll-failure': start_stop( { 'status': 500 }, refresh=slow ),
    'start-stop-names': start_stop( reply(), [ ( 'click', 'f', 'start' ) ], form( { 'x': 'a' }, { 'names': [ 'start', 'other' ] } ) ),
    'start-stop-show': start_stop( reply(), f=form( { 'x': 'a' }, { 'show': True } ) ),
    'start-stop-show-false': start_stop( reply(), f=form( { 'x': 'a' }, { 'show': False } ) ),
    # image
    'image': typed( 'image', 'image', None, svg ),
    'image-auto': typed( 'image', 'image', None, svg, refresh=slow ),
    'image-refresh': typed( 'image', 'image', None, svg, [ ( 'refresh', 'f' ) ] ),
    'image-fields': typed( 'image', 'image', None, svg, [ ( 'set', 'f', 'x', 'b' ), ( 'refresh', 'f' ) ], form=form( { 'x': 'a' } ) ),
    'image-failure': typed( 'image', 'image', None, { 'status': 500 } ),
    'image-grid': typed( 'image', 'image', { 'x': { 'min': -5, 'max': 5 }, 'y': { 'min': -5, 'max': 5 }, 'step_length': 8, 'axis_width': 4 }, svg, key='grid' ),
    'image-grid-labels': typed( 'image', 'image', { 'x': { 'min': 0, 'max': 8, 'step': 2 }, 'labels': { 'show': True }, 'grid_lines': { 'show': False }, 'x_offset': 20, 'y_offset': -30 }, svg, key='grid' ),
    # track
    'track-pixels': typed( 'track', 'track', { 'image': 'HOST/i.svg' }, { 'TRACK': '100,50' } ),
    'track-extent': { **typed( 'track', 'track', { 'image': 'HOST/i.svg', 'extent': '-2,-1.5,2,1.5' }, { 'TRACK': '1,1' }, [ ( 'refresh', 'f' ) ] ), 'fixed': [ 0 ] }, # dict | dict needs python 3.9; fixed: the old frontend draws the first point before it knows the extent
    'track-style': typed( 'track', 'track', { 'image': 'HOST/i.svg', 'radius': 20, 'fill': '#ff0000', 'stroke': '#0000ff', 'stroke_width': 5 }, { 'TRACK': '100,50' }, [ ( 'refresh', 'f' ) ] ),
    'host-wins-over-port': { 'frontend': { 'host': 'HOST', 'port': 1, 'feeds': { 'f': text() } }, 'responses': {}, 'actions': [] },
}

# configs for which only effective configuration (i.e. with defaults filled in) is compared; no browser actions
defaults = {
    'image': { 'f': {} },
    'image-refresh': { 'a': { 'refresh': { 'interval': 5 } }, 'b': { 'refresh': { 'interval': 0 } }, 'c': { 'refresh': { 'auto': True } }, 'd': { 'refresh': { 'interval': 3, 'auto': False } } },
    'image-grid': { 'a': { 'grid': {} }, 'b': { 'grid': { 'axis_width': 0, 'x': { 'min': -5, 'step': 0 }, 'grid_lines': { 'show': False, 'width': 0 }, 'labels': { 'show': True } } } },
    'text': { 'a': { 'type': 'text' }, 'b': { 'type': 'text', 'text': { 'show_lines': 7 }, 'height': 5, 'hint': 'h' }, 'c': { 'type': 'text', 'alert': False } },
    'csv': { 'a': { 'type': 'csv' }, 'b': { 'type': 'csv-table', 'csv': { 'fields': 'a,b', 'min': '1', 'min_color': '', 'max_color': 'blue', 'alert': True } } },
    'graph': { 'a': { 'type': 'graph' }, 'b': { 'type': 'graph', 'graph': { 'min': -5, 'max': 5, 'units': '%', 'thresholds': [ { 'value': 3, 'color': 'red' }, { 'value': -1, 'color': 'green' } ] } } },
    'track': { 'a': { 'type': 'track' }, 'b': { 'type': 'track', 'track': { 'scale': 0, 'radius': 0, 'extent': '1,2,3,4', 'trail': True, 'alpha_step': 0.1, 'fill': '#ffffff' } } },
    'map': { 'a': { 'type': 'map', 'map': { 'image': 'x.png', 'extent': '0,0,1,1' } }, 'b': { 'type': 'map', 'map': { 'image': 'x.png', 'extent': '0,0,1,1', 'imagery_set': 'Road', 'follow': True, 'bing_maps_key': 'k' } } },
    'stream': { 'a': { 'type': 'stream' }, 'b': { 'type': 'stream', 'xpath': 'x/y', 'stream': { 'autoplay': True } }, 'c': { 'type': 'stream', 'url': 'ws://127.0.0.1:1/z' } },
    'start_stop': { 'a': { 'type': 'start_stop' }, 'b': { 'type': 'start_stop', 'width': 600, 'form': { 'fields': { 'x': 1 } } } },
}

def substitute( value, port ): # case config -> actual config
    s = json.dumps( value ).replace( '"PORT"', str( port ) ).replace( 'HOST', f'http://127.0.0.1:{port}' ).replace( 'BARE', f'127.0.0.1:{port}' )
    return json.loads( s )

def restore( value, port ): # actual output -> comparable output
    return json.loads( json.dumps( value ).replace( f'127.0.0.1:{port}', 'BACKEND' ) )

# page-specific selectors
pages = {
    'feeds': {
        'ready': 'typeof feeds == "object" && Object.keys( feeds ).length > 0 && !!document.querySelector( "li.panel" )',
        'panel': 'f => document.getElementById( f.replace( /[\\[\\]\\/]/g, "_" ) )',
        'refresh': '.panel-refresh', 'alert': 'panel-alert', 'output': '.target pre', 'visible': 'p => p.style.display != "none"',
        'paths': '[ ...document.querySelectorAll( "li.panel" ) ].map( p => p.dataset.name )',
    },
    'cats': {
        'ready': '!!document.querySelector( ".panel" )',
        'panel': 'f => document.querySelector( `[data-feed="${ f }"]` )',
        'refresh': '.refresh', 'alert': 'alert', 'output': '.output pre', 'visible': 'p => !p.hidden',
        'paths': '[ ...document.querySelectorAll( ".panel" ) ].map( p => p.dataset.feed )',
    },
}

extras = { # page -> what to observe -> function of panel; results have to be the same for both pages
    'feeds': {
        'table': 'p => [ [ ...p.querySelectorAll( ".target th" ) ].map( e => e.textContent ), [ ...p.querySelectorAll( ".target tbody tr" ) ].map( r => [ ...r.children ].map( d => [ d.textContent, d.querySelector( "pre" ) ? getComputedStyle( d.querySelector( "pre" ) ).whiteSpace : "", [ ...d.querySelectorAll( "[style], b" ) ].map( e => [ e.tagName, e.style.color ? getComputedStyle( e ).color : "", e.textContent ] ), d.classList.contains( "text-right" ), d.colSpan ] ) ) ]',
        'graph': 'p => [ p.querySelector( ".graph-text" ).textContent.trim(), [ ...p.querySelectorAll( ".graph-y-label" ) ].map( e => [ e.textContent, Math.round( parseFloat( e.style.top ) ) ] ).sort(), [ ...p.querySelectorAll( ".graph-bar-col" ) ].filter( c => c.querySelector( ".graph-bar-bottom" ).style.height ).map( c => { const b = c.querySelector( ".graph-bar-bottom" ), t = c.querySelector( ".graph-bar-top" ); return [ Math.round( parseFloat( t.style.height ) ), Math.round( parseFloat( b.style.height ) ), getComputedStyle( b ).backgroundColor ]; } ), p.querySelectorAll( ".graph-bar-col" ).length ]',
        'start_stop': 'p => [ p.querySelector( ".form-results pre" )?.textContent ?? null, p.querySelector( ".success-message, .error-message" )?.textContent?.toLowerCase() ?? "", !!p.querySelector( ".error-message" ) ]',
        'image': 'p => { const i = p.querySelector( ".target img" ), c = p.querySelector( "canvas.grid" ); return [ i?.naturalWidth ?? 0, i?.naturalHeight ?? 0, c ? [ c.width, c.height, [ ...c.getContext( "2d" ).getImageData( 0, 0, c.width, c.height ).data ].reduce( ( a, v ) => ( a * 31 + v ) % 1000000007, 7 ) ] : null ]; }',
        'track': 'p => { const c = p.querySelector( "canvas" ); return [ c.width, c.height, Math.round( c.getBoundingClientRect().width ), [ ...c.getContext( "2d" ).getImageData( 0, 0, c.width, c.height ).data ].reduce( ( a, v ) => ( a * 31 + v ) % 1000000007, 7 ) ]; }',
    },
    'cats': {
        'table': 'p => [ [ ...p.querySelectorAll( ".output th" ) ].map( e => e.textContent ), [ ...p.querySelectorAll( ".output tbody tr" ) ].map( r => [ ...r.children ].map( d => [ d.textContent, d.querySelector( "pre" ) ? getComputedStyle( d.querySelector( "pre" ) ).whiteSpace : "", [ ...d.querySelectorAll( "[style], b" ) ].map( e => [ e.tagName, e.style.color ? getComputedStyle( e ).color : "", e.textContent ] ), d.classList.contains( "number" ), d.colSpan ] ) ) ]',
        'graph': 'p => [ p.querySelector( ".graph-text" ).textContent.trim(), [ ...p.querySelectorAll( ".graph-label" ) ].map( e => [ e.textContent, Math.round( parseFloat( e.style.top ) ) ] ).sort(), [ ...p.querySelectorAll( ".graph-bar" ) ].filter( b => b.style.height ).map( b => [ Math.round( parseFloat( b.style.top ) ), Math.round( parseFloat( b.style.top ) + parseFloat( b.style.height ) ), getComputedStyle( b ).backgroundColor ] ), p.querySelectorAll( ".graph-column" ).length ]',
        'start_stop': 'p => [ p.querySelector( ".result:not([hidden])" )?.textContent ?? null, p.querySelector( ".message" ).textContent, p.querySelector( ".message" ).classList.contains( "error" ) ]',
        'image': 'p => { const i = p.querySelector( ".frame img" ), c = p.querySelector( "canvas.grid:not([hidden])" ); return [ i?.naturalWidth ?? 0, i?.naturalHeight ?? 0, c ? [ c.width, c.height, [ ...c.getContext( "2d" ).getImageData( 0, 0, c.width, c.height ).data ].reduce( ( a, v ) => ( a * 31 + v ) % 1000000007, 7 ) ] : null ]; }',
        'track': 'p => { const c = p.querySelector( ".track > canvas" ); return [ c.width, c.height, Math.round( c.getBoundingClientRect().width ), [ ...c.getContext( "2d" ).getImageData( 0, 0, c.width, c.height ).data ].reduce( ( a, v ) => ( a * 31 + v ) % 1000000007, 7 ) ]; }',
    },
}

def script( page, body, *args ): return f'( ( panel, {", ".join( f"a{i}" for i in range( len( args ) ) ) or "none"} ) => {{ {body} }} )( {pages[page]["panel"]}, {", ".join( json.dumps( a ) for a in args ) or "0"} )'

def act( browser, page, action ):
    kind, feed, *rest = action
    if kind == 'click': done = browser.eval( script( page, 'const b = [ ...panel( a0 ).querySelectorAll( "form button" ) ].find( b => b.textContent.toLowerCase() == a1 ); if( !b ) { return false; } b.click(); return true;', feed, *rest ) )
    elif kind == 'set': done = browser.eval( script( page, 'const i = [ ...panel( a0 ).querySelectorAll( "input, select" ) ].find( i => i.name == a1 ); if( typeof a2 == "boolean" ) { i.checked = a2; } else { i.value = a2; } for( const e of [ "input", "change" ] ) { i.dispatchEvent( new Event( e, { bubbles: true } ) ); } return true;', feed, *rest ) )
    elif kind == 'enter':
        done = browser.eval( script( page, 'for( const c of panel( a0 ).querySelectorAll( "details, .collapse" ) ) { c.open = true; c.classList.add( "in" ); } const i = [ ...panel( a0 ).querySelectorAll( "input" ) ].find( i => i.name == a1 ); i.focus(); return document.activeElement === i;', feed, *rest ) )
        browser.enter()
    elif kind in ( 'refresh', 'auto' ): done = browser.eval( script( page, 'panel( a0 ).querySelector( a1 ).dispatchEvent( new MouseEvent( "click", { bubbles: true, shiftKey: a2 } ) ); return true;', feed, pages[page]['refresh'], kind == 'auto' ) )
    assert done, f'could not perform action: {action}'

def observe( browser, page, extra=None ):
    result = browser.eval( script( page, '''
        return Object.fromEntries( a0.map( path => {
            const p = panel( path );
            return [ path, {
                output: [ ...p.querySelectorAll( a1 ) ].map( e => ( e.innerHTML.replace( /&nbsp;/g, "\\u00a0" ) ) ),
                style: [ ...p.querySelectorAll( a1 ) ].map( e => e.getAttribute( "style" ) ).filter( s => s && s.includes( "color" ) ),
                alert: p.classList.contains( a2 ),
                fields: [ ...p.querySelectorAll( "form input, form select" ) ].map( i => [ i.name, i.type, i.type == "checkbox" ? i.checked : i.value, i.tagName == "INPUT" && i.readOnly ] ),
                buttons: [ ...p.querySelectorAll( "form button" ) ].map( b => [ b.textContent.toLowerCase(), b.disabled ] )
            } ];
        } ) );''', browser.eval( pages[page]['paths'] ), pages[page]['output'], pages[page]['alert'] ) )
    if extra:
        for path in result:
            result[path]['extra'] = browser.eval( f'( {extras[page][extra]} )( ( {pages[page]["panel"]} )( {json.dumps( path )} ) )' )
            del result[path]['output'], result[path]['style'] # cells, bars etc are observed instead
    return result

def replay( browser, page, url, site, backend, case ):
    '''list of observations: after loading and after each action'''
    import time
    backend.reset()
    backend.responses = { k: v['TRACK'] if isinstance( v, dict ) and 'TRACK' in v else v for k, v in case['responses'].items() }
    backend.responses['i.svg'] = svg
    site.configure( 'web.frontend.json', substitute( case['frontend'], backend.port ) )
    browser.open( site.url( url ) )
    browser.wait( pages[page]['ready'] )
    result = []
    def record():
        quiet, previous = 0, None # wait until nothing changes
        while quiet < 4:
            time.sleep( 0.05 )
            current = ( list( backend.requests ), backend.active, observe( browser, page, case.get( 'observe' ) ) )
            quiet = quiet + 1 if current == previous and backend.active == 0 else 0
            previous = current
        result.append( restore( { 'requests': backend.normalised(), 'feeds': current[2] }, backend.port ) )
        backend.requests.clear()
    record()
    for action in case['actions']:
        act( browser, page, action )
        record()
    return result

def suite( name ):
    '''name of subdirectory where the case is tested'''
    kind = next( iter( cases[name]['frontend']['feeds'].values() ) )
    kind = kind.get( 'type', 'image' ) if isinstance( kind, dict ) else 'text'
    if kind != 'text': return { 'track': 'image', 'start_stop': 'start-stop' }.get( kind, kind )
    for directory, prefixes in suites.items():
        if name.startswith( prefixes ): return directory
    return 'text'

suites = { # cases with text feeds only; by beginning of name; otherwise: text
    'fields': ( 'fields', 'dropdown', 'buttons-show-false', 'empty-form', 'no-fields' ),
    'buttons': ( 'submit', 'clear', 'names', 'query', 'wiki', 'enter' ),
    'hosts': ( 'host', 'port' ) }
