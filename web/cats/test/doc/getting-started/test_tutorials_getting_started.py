'''tutorials/getting_started.md: whatever it tells the reader to do works'''

import re, subprocess, sys, urllib.error, xml.dom.minidom
from common import *
from common_layouts import drag
import tutorial as t

name = 'getting_started.md'
source = ( t.directory / name ).read_text()

@pytest.fixture( scope='module' )
def running( tmp_path_factory ):
    if t.missing(): pytest.skip( f'not found: {", ".join( t.missing() )}' )
    r = t.tutorial( name, tmp_path_factory.mktemp( 'cats-tutorial' ) )
    r.extra = { 'tiles': 'plan.svg?{z}/{x}/{y}' }
    try:
        r.set_up()
        commands = { 'low': 'echo 10.9', 'fair': 'echo 11.5', 'good': 'echo 13', 'high': 'echo 15', 'hot': 'echo 1,900,81', 'cold': 'echo 1,900,80', 'slow': 'echo 1,799,20',
                     'fails': 'ls /nonexistent', 'empty': 'cat >/dev/null', 'slash': '/usr/bin/env', 'path': 'cd / && ls -d etc', 'stdin': 'cat' }
        r.backend.update( { k: { 'command': v } for k, v in commands.items() } )
        r.backend['late'] = { 'command': 'sleep 60', 'timeout': 1 }
        r.backend['arm-group'] = { 'left': { 'command': 'echo left' } }
        ( r.work / 'backend.json' ).write_text( json.dumps( r.backend ) )
        r.start()
        yield r
    finally: r.close()

@pytest.fixture
def page( browser, running ):
    def f( *paths, **feeds ):
        running.configure( paths, **feeds )
        browser.open( running.url )
        browser.wait( '!!document.querySelector( ".panel" )' )
    browser.resize( 1200, 900 )
    ( running.work / 'site/config/robot.json.layout' ).unlink( missing_ok=True )
    browser.open( running.url.replace( 'cats.html', 'cats/icon.svg' ) ) # storage is per port
    browser.eval( 'localStorage.clear()' )
    yield f
    browser.open( running.url.replace( 'cats.html', 'cats/icon.svg' ) )
    browser.eval( 'localStorage.clear()' )

alert = lambda f: f'{panel( f )}.classList.contains( "alert" )'
text_of = lambda f, selector='.output': f'{panel( f )}.querySelector( {json.dumps( selector )} )?.textContent.trim()'

# ---------- text of the tutorial ----------

plain = re.sub( r'`[^`]*`', '', t.prose( source ) ) # neither snippets nor code

def test_links():
    anchors = t.anchors( [ title for _, title in t.headings( source ) ] )
    links = re.findall( r'(?<!!)\[[^\]]*\]\(([^)]*)\)', t.prose( source ) )
    assert [ l for l in links if l.startswith( '#' ) and l[1:] not in anchors ] == []
    others = [ l for l in links if not l.startswith( '#' ) ]
    assert [ l for l in others if not l.startswith( 'http' ) ] == [] # gitlab wiki: no relative links to files of the project
    files = [ m for m in ( re.fullmatch( r'https://gitlab.com/orthographic/snark/-/(?:blob|tree)/master/web/cats/([^#]*)#?(.*)', l ) for l in others ) if m ]
    assert files and [ m[1] for m in files if not ( root / m[1] ).exists() ] == []
    readme = t.anchors( [ title for _, title in t.headings( ( root / 'readme.md' ).read_text() ) ] )
    assert [ m[2] for m in files if m[2] and m[2] not in readme ] == []

def test_table_of_contents():
    all = t.headings( source )
    expected = [ f'{"  " * ( level - 2 )}* [{title}](#{a})' for ( level, title ), a in zip( all, t.anchors( [ title for _, title in all ] ) ) if level > 1 and title != 'table of contents' ]
    assert t.section( source, 'table of contents' ).strip().split( '\n' ) == expected
    assert [ title for level, title in all if level == 2 ] == [ 'table of contents', 'overview', 'installation', 'getting started', 'widgets' ]
    assert [ level for level, _ in all if level == 1 ] == [ 1 ]

def test_images():
    used = set( re.findall( r'!\[[^\]]+\]\(images/([\w.-]+)\)', source ) )
    files = { p.name for p in ( t.directory / 'images' ).iterdir() }
    assert used == files - { 'overview.svg' } # drawn by hand, converted to png by record: svg is not mentioned in gitlab documentation
    xml.dom.minidom.parse( str( t.directory / 'images/overview.svg' ) )

def test_gitlab_markdown(): # https://docs.gitlab.com/user/markdown
    assert { language for language, _ in t.snippets( source ) } == { 'plaintext', 'bash', 'json' }
    assert len( re.findall( '^```', source, re.M ) ) == 2 * len( t.snippets( source ) )
    assert re.findall( r'</?(?!http)[a-z][^>]*>', plain ) == [] # html, or unescaped <placeholder>
    assert '$' not in plain # math
    assert re.findall( r'(?:^|\s)[@#!~%&]\w+', plain ) == [] # reference to user, issue, merge request, label, milestone, epic
    lines = t.prose( source ).split( '\n' )
    cells = lambda l: [ c.strip() for c in re.sub( r'`[^`]*`', 'x', l ).strip( '|' ).split( '|' ) ]
    for before, l, after in zip( [ '', *lines ], lines, [ *lines[1:], '' ] ):
        if not l.startswith( '|' ): continue
        assert not before or before.startswith( '|' ), l
        assert not after or after.startswith( '|' ), l
        if before: assert len( cells( l ) ) == len( cells( before ) ), l
        assert all( cells( l ) ), l # no empty cells
        for code in re.findall( '`[^`]*`', l ): assert '|' not in code, l
    assert all( re.match( r'> (\[!(note|tip|important|caution|warning)\]|\w|`)', l ) for l in lines if l.startswith( '>' ) )
    assert [ l for l in lines if re.match( r'\s*[-*] \[[ x~]\]', l ) ] == [] # task list

def test_every_feed_has_command_and_panel( tmp_path ):
    r = t.tutorial( name, tmp_path )
    r.set_up()
    assert set( r.feeds ) - set( r.backend ) == { 'video' } and set( r.backend ) <= set( r.feeds ) # stream: from websocketd

# ---------- documentation of widgets ----------

feed_types = re.findall( r"'([\w-]+)'", re.search( r'const feed_types = \[(.*?)\]', ( root / 'frontend/cats/js/config.js' ).read_text() )[1] )
widgets = t.section( source, 'widgets' )
documented = [ 'form', 'grid', *feed_types ]

def options( title ): return dict( re.findall( r'^\| `([^`]+)` \| (.*?) \| ', t.section( widgets, title ), re.M ) )

def examples( title ):
    blocks = t.snippets( t.section( widgets, title ) )
    feeds = [ json.loads( f'{{{body}}}' ) for language, body in blocks if language == 'json' ]
    replies = [ body for language, body in blocks if language == 'plaintext' and not body.startswith( '"' ) ]
    return feeds, replies

def test_all_types_documented():
    assert sorted( re.findall( r'^\| \[([\w-]+)\]\(#\1\) \|', widgets, re.M ) ) == sorted( feed_types )
    assert sorted( re.findall( '`([^`]+)`', re.search( r'^\| `type` \| `image` \| (.*?) \|$', widgets, re.M )[1] ) ) == sorted( feed_types )
    for f in documented: assert 'Purpose:' in t.section( widgets, f )

def test_snippets_of_widgets_are_tested():
    tested = sum( len( examples( f )[0] ) for f in documented )
    assert tested == sum( language == 'json' for language, _ in t.snippets( widgets ) )

def flatten( config, prefix='' ):
    result = {}
    for k, v in config.items(): result.update( flatten( v, f'{prefix}{k}/' ) if isinstance( v, dict ) else { prefix + k: v } )
    return result

not_in_config = { 'width', 'ok_label', 'hint', 'height', 'form/buttons/show' } # defaults are elsewhere in the code

optional = { # options without default
    'text': { 'style', 'height' }, 'csv-table': { 'csv/html' }, 'graph': { 'graph/units', 'graph/series' }, 'image': { 'ignore_size_limits' }, 'stream': { 'xpath' },
    'map': { 'map/tiles' }, 'start_stop': { 'form/fields', 'form/buttons/show' } }

@pytest.mark.parametrize( 'kind', feed_types )
def test_defaults( browser, site, kind ): # documentation against the code, both ways
    config = flatten( module( browser, site, 'config.js', f'm.with_defaults( "name", {json.dumps( { "type": kind } )}, {{ host: "h", websocket: "ws://w" }}, "h" )' ) )
    table = options( kind )
    if kind == 'csv-table': table = { **options( 'csv' ), **table }
    has_grid = 'grid' in table
    table = { **options( 'options of any widget' ), **table, **( options( 'grid' ) if has_grid else {} ) }
    for path, default in table.items():
        if path in not_in_config or path in ( 'grid', 'url', 'type', 'xpath' ) or ( kind == 'stream' and path.startswith( ( 'refresh/', 'alert' ) ) ): continue
        value = config.get( path )
        if default == 'none': assert not value, path
        elif default.startswith( '`' ) and default.endswith( '`' ):
            expected = default.strip( '`' )
            actual = value if isinstance( value, str ) else json.dumps( value or False if expected == 'false' else value )
            assert actual == expected, path
    internal = { 'type', 'url', 'view', 'show', 'grid/show' }
    assert ( set( config ) | optional.get( kind, set() ) ) - internal - set( table ) == set() # not documented

@pytest.mark.parametrize( 'title', [ 'grid', 'form', *feed_types ] )
def test_example_of_widget( browser, site, backend, show, stream, title ):
    feeds, replies = examples( title )
    assert feeds
    if title in feed_types: assert all( f['type'] == title for e in feeds for f in e.values() )
    assert bool( replies ) == ( title not in ( 'grid', 'image', 'stream' ) )
    browser.resize( 1200, 900 )
    ( site.directory / 'plan.svg' ).write_text( svg() )
    for example in feeds:
        ( path, config ), = example.items()
        backend.responses[path] = svg_reply if not replies else '20,30' if 'series' in config.get( 'graph', {} ) else replies[0]
        show( example, websocket=f'ws://127.0.0.1:{stream.port}/x', tiles=tile( site ) )
        if config.get( 'form', {} ).get( 'buttons' ): click( browser, path, config['form']['buttons']['show'][0] )
        browser.wait( f'{panel( path )}.querySelector( "time" ).textContent.trim()' )
        if title == 'map': # not shown until the library is loaded
            browser.wait( has( path, '.map canvas' ) )
            n = count( backend, path )
            until( lambda: count( backend, path ) >= n + 2 )
            done( browser )
        if title == 'start_stop': assert json.loads( replies[0] )['status']['code'] == 0 and browser.eval( f'!{button( path, "stop" )}.disabled' ) # shown as running
        assert browser.eval( f'[ ...{panel( path )}.querySelectorAll( ".body > .error:not([hidden])" ) ].map( e => e.textContent )' ) == []
        assert not browser.eval( f'[ "failed", "lost", "alert" ].some( c => {panel( path )}.classList.contains( c ) )' )

def test_json_of_start_stop_reply():
    r = t.tutorial( name, '/tmp' )
    assert set( json.loads( next( c for c in r.terminal if '"status"' in c ) ) ) == { 'status', 'running', 'fields', 'output' }

# ---------- backend ----------

def test_first_command( tmp_path ): # step 2: before publish.json
    if t.missing(): pytest.skip( f'not found: {", ".join( t.missing() )}' )
    r = t.tutorial( name, tmp_path )
    try:
        r.set_up()
        first = next( c for c in r.terminal if c.startswith( 'snark-webframes' ) )
        assert '--publish-config' not in first
        r.run( f'{first} --port={r.ports["webframes"]}', r.ports['webframes'] )
        assert re.fullmatch( r'\d\d:\d\d:\d\d\n', r.get( 'clock' ) )
    finally: r.close()

@pytest.mark.parametrize( 'path, expected', [
    ( 'clock', r'\d\d:\d\d:\d\d' ),
    ( 'messages', r'\d\d:\d\d:\d\d all is well' ),
    ( 'battery', r'1\d(\.\d+)?' ),
    ( 'motors', r'(\d,\d+,\d+\n?){4}' ),
    ( 'camera', r'<svg .*</svg>' ),
    ( 'position', r'-?[\d.e-]+,-?[\d.e-]+' ),
    ( 'gps', r'151\.\d{6},-33\.\d{6}' ), # used to be rounded to 100 metres
    ( 'log', r'\{.*\}' ),
    ( 'temperature', r'2\d' ) ] )
def test_command( running, path, expected ): assert re.fullmatch( expected, running.get( path ).strip(), re.S )

def test_arm_command( running ):
    command = 'web%2Ffeeds%2Fcommand='
    assert running.get( f'arm?joint=elbow&angle=45&speed=0.5&careful=true&{command}move' ) == 'moving elbow to 45 degrees\ncarefully\n'
    assert running.get( f'arm?joint=wrist&angle=30&speed=1&{command}move' ) == 'moving wrist to 30 degrees\n'
    assert running.get( f'arm?{command}query' ) == 'angle=30\nspeed=1\n'

@pytest.mark.parametrize( 'bad', [ '..%2Fx', 'a%20b', '%24(id)', 'A', '' ] )
def test_log_refuses_bad_name( running, bad ):
    reply = json.loads( running.get( f'log?name={bad}&command=start' ) )
    assert reply['status']['code'] == 1 and reply['running']['status'] == 0

def test_stdin( running ): assert running.get( 'stdin?_=1&a=&b=0&web%2Ffeeds%2Fcommand=move' ) == 'b=0\nweb/feeds/command=move\n' # empty ones are dropped

@pytest.mark.parametrize( 'path, status', [ ( 'fails', 500 ), ( 'slash', 500 ), ( 'late', 500 ), ( 'nonexistent', 404 ) ] )
def test_troubleshooting_status( running, path, status ):
    with pytest.raises( urllib.error.HTTPError ) as e: running.get( path )
    assert e.value.code == status

def test_troubleshooting_replies( running ):
    assert running.get( 'empty' ) == ''
    assert running.get( 'path' ) == 'etc\n'
    assert running.get( 'arm-group/left' ) == 'left\n'

# ---------- page ----------

def test_clock( browser, page ):
    page( 'clock' )
    seen = browser.wait( f'{text_of( "clock" )}' )
    browser.wait( f'{text_of( "clock" )} != {json.dumps( seen )}' ) # refreshed
    click( browser, 'clock', '⟳', shift=True )
    assert not browser.eval( f'{panel( "clock" )}.classList.contains( "auto" )' )

def test_messages( browser, page, running ):
    page( messages={ **running.feeds['messages'], 'refresh': fast } )
    browser.wait( f'{panel( "messages" )}.querySelectorAll( ".output pre" ).length == 5' )
    time.sleep( 0.3 )
    assert browser.eval( f'{panel( "messages" )}.querySelectorAll( ".output pre" ).length' ) == 5

@pytest.mark.parametrize( 'path, color, is_alert', [ ( 'low', 'red', True ), ( 'fair', 'orange', False ), ( 'good', 'green', False ), ( 'high', 'rgb(217, 83, 79)', True ) ] )
def test_battery( browser, page, running, path, color, is_alert ):
    page( **{ path: running.feeds['battery'] } )
    browser.wait( f'{text_of( path, ".graph-text" )}.endsWith( "V" )' )
    assert browser.eval( f'{panel( path )}.querySelector( ".graph-column:last-child .graph-bar" ).style.background' ) == color
    assert browser.eval( alert( path ) ) == is_alert

@pytest.mark.parametrize( 'path, color', [ ( 'hot', 'red' ), ( 'slow', 'orange' ), ( 'cold', None ) ] )
def test_motors( browser, page, running, path, color ):
    page( **{ path: running.feeds['motors'] } )
    colors = browser.wait( f'( r => r.length > 0 && r )( [ ...{panel( path )}.querySelectorAll( "td pre" ) ].map( e => e.style.color ) )' )
    assert [ c for c in colors if c ] == ( [ color ] if color else [] )
    assert browser.eval( alert( path ) ) == bool( color )

def test_camera( browser, page ):
    page( 'camera' )
    browser.wait( f'{panel( "camera" )}.querySelector( "img" )?.naturalWidth == 400' )
    assert not browser.eval( f'{panel( "camera" )}.querySelector( "canvas.grid" ).hidden' )

def test_position( browser, page ):
    page( 'position' )
    browser.wait( f'{panel( "position" )}.querySelector( "time" ).textContent.trim() && {panel( "position" )}.querySelector( ".frame" ).style.backgroundImage.includes( "plan.svg" )' )
    assert browser.eval( error( 'position' ) ) == ''

def test_gps( browser, page ):
    page( 'gps' )
    browser.wait( f'!!{panel( "gps" )}.querySelector( ".map canvas" )' )
    browser.wait( f'{panel( "gps" )}.querySelector( "time" ).textContent.trim()' )
    assert browser.eval( error( 'gps' ) ) == ''

def test_arm( browser, page ):
    angle = f'{panel( "arm" )}.querySelector( "[name=angle]" )'
    page( 'arm' )
    assert browser.eval( f'[ ...{panel( "arm" )}.querySelectorAll( ".buttons button" ) ].map( b => b.textContent )' ) == [ 'move', 'query', 'clear' ]
    assert browser.eval( f'[ ...{panel( "arm" )}.querySelectorAll( "[name]" ) ].map( e => [ e.name, e.type ] )' ) == [ [ 'joint', 'select-one' ], [ 'angle', 'number' ], [ 'speed', 'number' ], [ 'careful', 'checkbox' ] ]
    click( browser, 'arm', 'move' )
    browser.wait( f'{output( "arm" )} == "moving shoulder to 45 degrees\\ncarefully"' )
    browser.eval( f'( {angle}.value = 99, 1 )' )
    click( browser, 'arm', 'query' )
    browser.wait( f'{angle}.value == "45"' )

def test_log( browser, page, running ):
    disabled = lambda b: f'{button( "log", b )}.disabled'
    log = running.work / 'test.log'
    page( log={ **running.feeds['log'], 'refresh': { 'interval': 0.3, 'auto': True } } )
    browser.wait( f'{disabled( "stop" )} && {message( "log" )} == "stopped"' )
    click( browser, 'log', 'start' )
    browser.wait( f'{disabled( "start" )} && !{disabled( "stop" )} && /^[1-9]\\d* lines$/.test( {text_of( "log", ".result" )} )' )
    page( log={ **running.feeds['log'], 'refresh': { 'interval': 0.3, 'auto': True } } ) # the process outlives the page
    browser.wait( f'!{disabled( "stop" )} && {message( "log" )} == "logging"' )
    click( browser, 'log', 'stop' )
    browser.wait( f'{disabled( "stop" )} && {message( "log" )} == "stopped"' )
    size = log.stat().st_size
    time.sleep( 1 )
    assert log.stat().st_size == size

def test_temperature( browser, page ):
    page( 'temperature' )
    browser.wait( f'/^2\\d$/.test( {text_of( "temperature" )} )' )
    assert browser.eval( f'{panel( "temperature" )}.querySelector( "pre" ).style.color' ) == 'yellow'

def test_video( browser, page ):
    page( 'video' )
    src = f'{image( "video" )}?.src'
    seen = browser.wait( src )
    browser.wait( f'{src} != {json.dumps( seen )}' )

def test_whole_dashboard( browser, page, running ):
    page( *running.feeds )
    assert browser.eval( '[ ...document.querySelectorAll( ".panel" ) ].map( p => p.dataset.feed )' ) == list( running.feeds )
    browser.wait( '[ ...document.querySelectorAll( ".panel:not([data-feed=arm]) time" ) ].every( e => e.textContent.trim() )' )
    assert browser.eval( '[ ...document.querySelectorAll( ".panel.failed, .panel.lost" ) ].map( p => p.dataset.feed )' ) == []

def test_captions( browser, page ): # what the tutorial calls settings and buttons
    page( 'clock' )
    section = t.section( source, 'step 10: arrange the page' ) + t.section( source, 'step 11: when things go wrong' )
    captions = browser.eval( '[ ...document.querySelectorAll( "#menu .globals button, #menu .globals label span" ) ].map( e => e.textContent )' )
    for c in ( 'save layout as', 'export layout', 'import layout', 'reset layout', 'autosave layout', 'keep last values when connection is lost' ):
        assert f'`{c}`' in section and c in captions
    assert 'alert beep' in captions and '`alert beep`' in source
    assert browser.eval( f'[ ...{panel( "clock" )}.querySelectorAll( ".head button" ) ].map( b => b.textContent ).sort().join( "" )' ) == ''.join( sorted( '⠿⟳⚙–×' ) )
    assert browser.eval( 'document.getElementById( "save" ).textContent' ) in section

def test_drag( browser, page ):
    page( 'clock', 'temperature' )
    browser.wait( f'{text_of( "clock" )} && {text_of( "temperature" )}' )
    drag( browser, 'temperature', 100, 200 )
    browser.wait( '!document.getElementById( "save" ).hidden' )

def test_closed_panel( browser, page ):
    page( 'clock', 'temperature' )
    click( browser, 'clock', '×' )
    browser.wait( 'document.getElementById( "hidden-count" ).textContent == "hidden: 1"' )
    setting( browser, 'clock', 'view', 'show' )
    browser.wait( f'!{panel( "clock" )}.hidden' )

def test_share( browser, page, running ): # exported file, renamed as in the tutorial, is what others see
    page( 'clock' )
    browser.wait( text_of( 'clock' ) )
    click( browser, 'clock', '–' )
    browser.eval( '( URL.createObjectURL = b => { window.exported = b; return "#"; }, HTMLAnchorElement.prototype.click = function() { window.exported_name = this.download; }, 1 )' )
    command( browser, 'export layout' )
    move = running.command( 'mv ' ).split()
    assert move[1].rpartition( '/' )[2] == browser.eval( 'window.exported_name' )
    pathlib.Path( move[2] ).write_text( browser.eval( 'window.exported.text()' ) )
    browser.eval( 'localStorage.clear()' )
    page( 'clock' )
    browser.wait( f'{panel( "clock" )}.querySelector( ".body" ).hidden' )

def test_several_pages( browser, page, running ):
    ( running.work / 'site/config/other.json' ).write_text( json.dumps( { **running.frontend, 'feeds': {} } ) )
    try:
        page( 'clock' )
        assert sorted( browser.eval( '[ ...document.getElementById( "config" ).options ].map( o => o.value )' ) ) == [ 'config/other.json', 'config/robot.json' ]
    finally: ( running.work / 'site/config/other.json' ).unlink()

def test_errors( browser, page, running ):
    page( fails=text(), empty=text(), nonsense=text( type='nonsense' ), clock=text() )
    browser.wait( f'{alert( "fails" )} && {alert( "empty" )} && {text_of( "clock" )}' )
    assert 'unrecognised feed type' in browser.eval( f'{panel( "nonsense" )}.textContent' )
    assert not browser.eval( lost( 'fails' ) )

def test_broken_config( browser, page, running ):
    broken = running.work / 'site/config/broken.json'
    broken.write_text( '{ "port": 7000, }' )
    try:
        assert subprocess.run( [ sys.executable, '-m', 'json.tool', broken ], capture_output=True ).returncode != 0
        browser.open( running.url.replace( 'robot.json', 'broken.json' ) )
        browser.wait( 'document.querySelector( "main" ).textContent.includes( "error reading config/broken.json" )' )
    finally: broken.unlink()

def test_lost_connection( browser, page, running ): # last: restarts snark-webframes
    page( 'clock', 'temperature', quiet={ **running.feeds['clock'], 'url': running.localise( 'http://localhost:7000/clock' ), 'alert': False } )
    browser.wait( f'{text_of( "clock" )} && {text_of( "temperature" )} && {text_of( "quiet" )}' )
    running.stop( running.webframes )
    try:
        browser.wait( ' && '.join( lost( f ) for f in ( 'clock', 'temperature', 'quiet' ) ) )
        assert browser.eval( f'{text_of( "clock" )}' ) and browser.eval( timestamp( 'clock' ) ).startswith( 'connection lost; last seen' )
        assert browser.eval( alert( 'clock' ) ) and not browser.eval( alert( 'quiet' ) )
    finally: running.start_webframes()
    browser.wait( ' && '.join( f'!{lost( f )}' for f in ( 'clock', 'temperature', 'quiet' ) ) )
