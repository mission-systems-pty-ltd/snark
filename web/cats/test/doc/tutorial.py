'''extract snippets of a tutorial and run them, as its reader would'''

import json, os, pathlib, re, shutil, signal, socket, subprocess, sys, time, urllib.request
import driver

root = pathlib.Path( __file__ ).resolve().parents[2]
directory = root / 'tutorials'

ports = { 'webframes': 7000, 'web': 8080, 'video': 8888, 'sensor': 4567 } # as in the text
required = [ 'bash', 'io-publish', 'name-value-convert', 'setsid', 'snark-webframes', 'websocketd' ]

def missing(): return [ p for p in required if not shutil.which( p ) ]

snippets = lambda text: re.findall( r'^```(\w*)\n(.*?)^```$', text, re.S | re.M )

prose = lambda text: re.sub( r'^```.*?^```$', '', text, flags=re.S | re.M ) # without snippets

def headings( text ): return [ ( len( level ), title ) for level, title in re.findall( r'^(#+) (.*)$', prose( text ), re.M ) ]

def anchors( titles ): # as gitlab makes them: https://docs.gitlab.com/user/markdown/#heading-anchors
    result = []
    for t in titles:
        a = re.sub( r'[^\w -]', '', t.lower() ).replace( ' ', '-' )
        n = sum( re.fullmatch( rf'{re.escape( a )}(-\d+)?', r ) is not None for r in result )
        result.append( f'{a}-{n}' if n else a )
    return result

def section( text, title ): # from heading to the next one of the same or higher level
    found = re.search( rf'^(#+) {re.escape( title )}\n', text, re.M )
    assert found, f'section not found: {title}'
    rest = text[found.end():]
    end = re.search( rf'^#{{1,{len( found[1] )}}} \w', re.sub( r'^```.*?^```$', lambda m: re.sub( '#', ' ', m[0] ), rest, flags=re.S | re.M ), re.M )
    return rest[:end.start()] if end else rest

class tutorial:
    '''snippets of section getting started: ```bash: run as is; ```json: feeds to add, with command: to backend.json, otherwise: to frontend.json; ```plaintext: commands to run in a terminal and illustrations'''

    def __init__( self, name, work, own_ports=True ):
        self.text = section( ( directory / name ).read_text(), 'getting started' )
        self.work = pathlib.Path( work )
        self.ports = { k: driver.free_port() for k in ports } if own_ports else dict( ports ) # own: to run in parallel
        self.processes = []
        blocks = snippets( self.text )
        assert { language for language, _ in blocks } == { 'plaintext', 'bash', 'json' }
        self.terminal = [ self.localise( body ).strip() for language, body in blocks if language == 'plaintext' ]
        self.script = self.localise( '\n'.join( body for language, body in blocks if language == 'bash' ) )
        self.backend, self.feeds = {}, {}
        for body in ( body for language, body in blocks if language == 'json' ):
            for path, config in json.loads( self.localise( f'{{{body}}}' ) ).items():
                feeds = self.backend if 'command' in config else self.feeds
                assert path not in feeds, path
                feeds[path] = config

    def localise( self, s ):
        for k, port in ports.items(): s = re.sub( rf'\b{port}\b', str( self.ports[k] ), s )
        return s.replace( '~/src/snark/web/cats', str( root ) ).replace( '~/cats-tutorial', str( self.work ) )

    def command( self, start, containing='' ):
        found = [ c for c in self.terminal if c.startswith( start ) and containing in c ]
        assert found, f'{start}: not found in the tutorial'
        return found[0]

    def set_up( self ):
        subprocess.run( [ 'bash', '-e', '-c', self.script ], check=True, cwd=self.work, env={ **os.environ, 'HOME': str( self.work ) } ) # home: in case something has not been localised
        def add( name, entries, section=None ):
            path = self.work / name
            config = json.loads( path.read_text() )
            ( config[section] if section else config ).update( entries )
            path.write_text( json.dumps( config, indent=4 ) )
            return config
        self.backend = add( 'backend.json', self.backend )
        self.frontend = add( 'site/config/robot.json', self.feeds, 'feeds' )
        self.feeds = self.frontend['feeds']
        websocket = next( c for c in self.terminal if c.startswith( '"websocket"' ) )
        self.frontend.update( json.loads( '{' + websocket.rstrip( ',' ) + '}' ) )

    def run( self, command, port=None ):
        with open( self.work / 'log.txt', 'a' ) as log: p = subprocess.Popen( [ 'bash', '-c', command ], cwd=self.work, stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True )
        self.processes.append( p )
        if port: self.wait_port( port )
        return p

    @staticmethod
    def wait_port( port ): driver.retry( lambda: socket.create_connection( ( 'localhost', port ) ).close() )

    def stop( self, p ):
        for s in ( signal.SIGTERM, signal.SIGKILL ): # kill anyway: others in the group may outlive bash, e.g. io-publish
            try: os.killpg( p.pid, s )
            except ProcessLookupError: pass
            try: p.wait( 5 )
            except subprocess.TimeoutExpired: pass
            time.sleep( 0.1 )

    def start_webframes( self ): self.webframes = self.run( self.command( 'snark-webframes', '--publish-config' ) + f' --port={self.ports["webframes"]}', self.ports['webframes'] )

    def start( self ):
        self.run( self.command( 'python3 -m http.server' ), self.ports['web'] )
        self.run( self.command( 'while true', 'io-publish' ), self.ports['sensor'] )
        self.run( self.command( 'websocketd' ), self.ports['video'] )
        self.start_webframes()

    def close( self ):
        pid = self.work / 'logger.pid' # detached on purpose
        if pid.exists():
            try: os.killpg( int( pid.read_text() ), signal.SIGKILL )
            except ( ProcessLookupError, ValueError ): pass
        for p in reversed( self.processes ): self.stop( p )

    def get( self, path ): return urllib.request.urlopen( f'http://localhost:{self.ports["webframes"]}/{path}', timeout=20 ).read().decode()

    def configure( self, paths=None, **feeds ): # only given feeds, plus extra ones; map without internet
        config = { **self.frontend, 'feeds': { **{ k: self.feeds[k] for k in ( self.feeds if paths is None else paths ) }, **feeds } }
        ( self.work / 'site/config/robot.json' ).write_text( json.dumps( { **config, **self.extra }, indent=4 ) )

    extra = {}

    @property
    def url( self ): return self.localise( re.search( r'<(http://localhost:8080/cats.html[^>]*)>', self.text )[1] )
