'''minimal headless browser drivers: chrome over cdp, firefox over webdriver bidi; only python3-websockets required'''

import json, os, pathlib, shutil, socket, subprocess, sys, tempfile, time, urllib.request

try: from websockets.sync.client import connect
except ImportError: connect = None

port_locks = [] # kept until the end of the process

def free_port():
    '''port for a process that cannot choose one itself; never the same for suites run in parallel: locked by file, outside of the range from which system assigns ports'''
    import fcntl, random
    directory = pathlib.Path( tempfile.gettempdir() ) / f'cats-test-ports-{os.getuid()}'
    directory.mkdir( exist_ok=True )
    for _ in range( 1000 ):
        port = random.randrange( 20000, 32000 )
        lock = open( directory / str( port ), 'w' )
        try:
            fcntl.flock( lock, fcntl.LOCK_EX | fcntl.LOCK_NB )
            with socket.socket() as s: s.bind( ( '127.0.0.1', port ) )
        except OSError: lock.close(); continue
        port_locks.append( lock )
        return port
    raise RuntimeError( 'no free ports found' )

def find( name ):
    return next( ( p for p in map( shutil.which, { 'chrome': [ 'google-chrome', 'chromium', 'chromium-browser' ], 'firefox': [ 'firefox' ] }[name] ) if p ), None )

def retry( f, seconds=20 ):
    deadline = time.time() + seconds
    while True:
        try: return f()
        except Exception:
            if time.time() > deadline: raise
            time.sleep( 0.1 )

class browser:
    def __init__( self, command, profile_root=None ):
        self.profile = tempfile.mkdtemp( prefix='cats-test-', dir=profile_root )
        self.port = free_port()
        self.process = subprocess.Popen( [ a.format( profile=self.profile, port=self.port ) for a in command ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True ) # python does not pass locks of ports to subprocesses
        self.id = 0

    def call( self, method, params ):
        self.id += 1
        self.socket.send( json.dumps( { 'id': self.id, 'method': method, 'params': params, **self.extra } ) )
        while True:
            reply = json.loads( self.socket.recv( timeout=30 ) )
            if reply.get( 'id' ) != self.id: continue
            if 'error' in reply: raise RuntimeError( f'{method}: {reply}' )
            return reply['result']

    extra = {}

    def open( self, url ): # browser may abort loading of scripts: reload, but only if the page says so
        for attempt in range( 3 ):
            self.navigate( url )
            time.sleep( 0.02 )
            if not self.eval( '!!document.getElementById( "load-error" ) && !document.getElementById( "load-error" ).hidden' ): return
            print( f'{url}: scripts not loaded, attempt {attempt + 1}', file=sys.stderr )

    def wait( self, expression, seconds=10 ):
        deadline, error = time.time() + seconds, None
        while time.time() < deadline:
            try:
                value, error = self.eval( expression ), None
                if value: return value
            except RuntimeError as e: error = e # e.g. element does not exist yet
            time.sleep( 0.05 )
        raise TimeoutError( f'timed out waiting for: {expression}' + ( f'; last error: {error}' if error else '' ) )

    def close( self ):
        try: self.socket.close()
        except Exception: pass
        try: os.killpg( self.process.pid, 15 )
        except ProcessLookupError: pass
        try: self.process.wait( 5 )
        except subprocess.TimeoutExpired: os.killpg( self.process.pid, 9 )
        for _ in range( 20 ): # child processes of the browser may still be writing
            shutil.rmtree( self.profile, ignore_errors=True )
            if not os.path.exists( self.profile ): break
            time.sleep( 0.1 )

class chrome( browser ):
    # chrome installs default extensions into a new profile about 2 seconds after start, which aborts requests in progress: net::ERR_ABORTED
    quiet = [ '--disable-extensions', '--disable-default-apps', '--disable-background-networking', '--disable-component-update', '--disable-sync' ]

    def __init__( self ):
        super().__init__( [ find( 'chrome' ), '--headless=new', '--disable-gpu', '--no-first-run', *self.quiet, '--window-size=1200,900', '--user-data-dir={profile}', '--remote-debugging-port={port}', 'about:blank' ] )
        self.version = retry( lambda: json.load( urllib.request.urlopen( f'http://127.0.0.1:{self.port}/json/version' ) ) )
        self.target = None

    def navigate( self, url ): # each page in its own tab: no leftovers from the previous page
        previous, self.target = self.target, self._http( 'new?about:blank', 'PUT' )
        if previous: self.socket.close(); self._http( f'close/{previous["id"]}' )
        self.socket = connect( self.target['webSocketDebuggerUrl'], max_size=None )
        self.call( 'Page.enable', {} )
        self.call( 'Page.navigate', { 'url': url } )
        self.wait( 'location.href != "about:blank" && document.readyState == "complete"' )

    def _http( self, command, method='GET' ):
        reply = urllib.request.urlopen( urllib.request.Request( f'http://127.0.0.1:{self.port}/json/{command}', method=method ), timeout=10 ).read()
        return json.loads( reply ) if command.startswith( 'new' ) else None

    def eval( self, expression ):
        result = self.call( 'Runtime.evaluate', { 'expression': f'( async () => JSON.stringify( await ( {expression} ) ) )()', 'awaitPromise': True, 'returnByValue': True } )
        if 'exceptionDetails' in result: raise RuntimeError( str( result['exceptionDetails'] ) )
        value = result['result'].get( 'value' )
        return None if value is None else json.loads( value )

    def enter( self ): # press enter key
        for kind in ( 'keyDown', 'keyUp' ): self.call( 'Input.dispatchKeyEvent', { 'type': kind, 'key': 'Enter', 'code': 'Enter', 'windowsVirtualKeyCode': 13, **( { 'text': '\r' } if kind == 'keyDown' else {} ) } )

    def drag( self, points, drop=True ): # points: [ ( x, y ), ... ]
        def send( kind, p, **kwargs ): self.call( 'Input.dispatchMouseEvent', { 'type': kind, 'x': p[0], 'y': p[1], **kwargs } )
        send( 'mouseMoved', points[0] )
        send( 'mousePressed', points[0], button='left', buttons=1, clickCount=1 )
        for p in points[1:]: send( 'mouseMoved', p, button='left', buttons=1 )
        if drop: self.drop( points[-1] )

    def drop( self, p ): self.call( 'Input.dispatchMouseEvent', { 'type': 'mouseReleased', 'x': p[0], 'y': p[1], 'button': 'left', 'clickCount': 1 } )

    def key( self, name ):
        for kind in ( 'keyDown', 'keyUp' ): self.call( 'Input.dispatchKeyEvent', { 'type': kind, 'key': name, 'code': name } )

    def resize( self, width, height ): self.call( 'Emulation.setDeviceMetricsOverride', { 'width': width, 'height': height, 'deviceScaleFactor': 1, 'mobile': False } )

    def screenshot( self, filename, width, height ):
        import base64
        self.call( 'Emulation.setDeviceMetricsOverride', { 'width': width, 'height': height, 'deviceScaleFactor': 1, 'mobile': False } )
        pathlib.Path( filename ).write_bytes( base64.b64decode( self.call( 'Page.captureScreenshot', {} )['data'] ) )

class firefox( browser ):
    def __init__( self ):
        snap = pathlib.Path.home() / 'snap/firefox/common' # firefox as snap cannot see other directories
        super().__init__( [ find( 'firefox' ), '--headless', '--no-remote', '--profile', '{profile}', '--remote-debugging-port', '{port}', 'about:blank' ], snap if snap.is_dir() else None )
        self.socket = retry( lambda: connect( f'ws://127.0.0.1:{self.port}/session', max_size=None ), 40 )
        self.call( 'session.new', { 'capabilities': {} } )
        self.context = self.call( 'browsingContext.getTree', {} )['contexts'][0]['context']

    def navigate( self, url ): self.call( 'browsingContext.navigate', { 'context': self.context, 'url': url, 'wait': 'complete' } )

    def eval( self, expression ):
        result = self.call( 'script.evaluate', { 'expression': f'( async () => JSON.stringify( await ( {expression} ) ) )()', 'target': { 'context': self.context }, 'awaitPromise': True } )
        if result['type'] != 'success': raise RuntimeError( str( result ) )
        value = result['result'].get( 'value' )
        return None if value is None else json.loads( value )

    def enter( self ):
        self.call( 'input.performActions', { 'context': self.context, 'actions': [ { 'type': 'key', 'id': 'keyboard', 'actions': [ { 'type': 'keyDown', 'value': '\ue007' }, { 'type': 'keyUp', 'value': '\ue007' } ] } ] } )

    def drag( self, points, drop=True ):
        move = lambda p: { 'type': 'pointerMove', 'x': round( p[0] ), 'y': round( p[1] ), 'duration': 0 }
        actions = [ move( points[0] ), { 'type': 'pointerDown', 'button': 0 }, *map( move, points[1:] ), *( [ { 'type': 'pointerUp', 'button': 0 } ] if drop else [] ) ]
        self.call( 'input.performActions', { 'context': self.context, 'actions': [ { 'type': 'pointer', 'id': 'mouse', 'parameters': { 'pointerType': 'mouse' }, 'actions': actions } ] } )

    def drop( self, p ): self.call( 'input.performActions', { 'context': self.context, 'actions': [ { 'type': 'pointer', 'id': 'mouse', 'parameters': { 'pointerType': 'mouse' }, 'actions': [ { 'type': 'pointerUp', 'button': 0 } ] } ] } )

    def key( self, name ):
        value = { 'Escape': '\ue00c', 'ArrowLeft': '\ue012', 'ArrowUp': '\ue013', 'ArrowRight': '\ue014', 'ArrowDown': '\ue015' }[name]
        self.call( 'input.performActions', { 'context': self.context, 'actions': [ { 'type': 'key', 'id': 'keyboard', 'actions': [ { 'type': 'keyDown', 'value': value }, { 'type': 'keyUp', 'value': value } ] } ] } )

    def resize( self, width, height ): self.call( 'browsingContext.setViewport', { 'context': self.context, 'viewport': { 'width': width, 'height': height } } )

    def close( self ):
        try: self.call( 'browser.close', {} )
        except Exception: pass
        super().close()

classes = { 'chrome': chrome, 'firefox': firefox }

def start( name ): # browser rarely fails to start on a very busy machine: launch it again; tests themselves are never repeated
    for attempt in range( 3 ):
        b = classes[name].__new__( classes[name] )
        try: b.__init__(); return b
        except Exception as e:
            print( f'{name}: not started, attempt {attempt + 1}: {e}', file=sys.stderr )
            if hasattr( b, 'process' ): b.close()
            if attempt == 2: raise
