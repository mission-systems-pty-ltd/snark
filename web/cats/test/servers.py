'''web server for frontend pages and mock backend'''

import functools, http.server, json, pathlib, re, shutil, tempfile, threading, time, urllib.parse

try:
    ThreadingHTTPServer = http.server.ThreadingHTTPServer
except AttributeError:
    import socketserver
    class ThreadingHTTPServer( socketserver.ThreadingMixIn, http.server.HTTPServer ):
        daemon_threads = True

class server( ThreadingHTTPServer ):
    daemon_threads = True
    request_queue_size = 128
    def __init__( self, handler ):
        super().__init__( ( '127.0.0.1', 0 ), handler )
        self.port = self.server_address[1]
        threading.Thread( target=self.serve_forever, kwargs={ 'poll_interval': 0.02 }, daemon=True ).start()
    def handle_error( self, request, client_address ): pass # browser dropped connection

class site( server ): # plain web server: cats, config directory, examples
    def __init__( self, frontend ):
        self.directory = pathlib.Path( tempfile.mkdtemp( prefix='cats-site-' ) )
        for p in frontend.iterdir(): ( self.directory / p.name ).symlink_to( p.resolve() )
        if ( self.directory / 'config' ).is_symlink(): ( self.directory / 'config' ).unlink()
        ( self.directory / 'config' ).mkdir()
        class handler( http.server.SimpleHTTPRequestHandler ):
            def log_message( self, *_ ): pass
            def end_headers( self ): self.send_header( 'Cache-Control', 'no-store' ); super().end_headers()
        super().__init__( functools.partial( handler, directory=str( self.directory ) ) )

    def configure( self, name, config ): ( self.directory / 'config' / name ).write_text( config if isinstance( config, str ) else json.dumps( config ) )

    def url( self, path='' ): return f'http://127.0.0.1:{self.port}/{path}'

    def close( self ):
        self.shutdown(); self.server_close()
        shutil.rmtree( self.directory )

class backend( server ):
    '''mock snark-webframes: responses: path -> text or dict( body, status, reason, delay )'''
    def __init__( self ):
        self.lock = threading.Lock()
        self.active = 0
        self.reset()
        outer = self
        class handler( http.server.BaseHTTPRequestHandler ):
            def log_message( self, *_ ): pass
            def do_GET( self ):
                path = urllib.parse.unquote( self.path.partition( '?' )[0].strip( '/' ) )
                r = outer.responses.get( path, 'ok\n' )
                if not isinstance( r, dict ): r = { 'body': r }
                with outer.lock:
                    outer.requests.append( self.path )
                    outer.active += 1
                    outer.max_active = max( outer.max_active, outer.active )
                time.sleep( r.get( 'delay', 0 ) )
                with outer.lock: outer.active -= 1
                if r.get( 'drop' ): self.close_connection = True; return
                body = r.get( 'body', '' ).encode()
                self.send_response( r.get( 'status', 200 ), r.get( 'reason' ) )
                self.send_header( 'Content-Type', r.get( 'type', 'text/plain' ) )
                self.send_header( 'Content-Length', str( len( body ) ) )
                self.send_header( 'Access-Control-Allow-Origin', '*' )
                self.end_headers()
                self.wfile.write( body )
        super().__init__( handler )

    def reset( self ):
        deadline = time.time() + 10
        while self.active > 0 and time.time() < deadline: time.sleep( 0.02 ) # requests left by the previous test
        with self.lock: self.requests, self.responses, self.max_active = [], {}, 0

    def normalised( self ): return sorted( re.sub( r'([?&]_=)\d+', r'\1TIME', r ) for r in self.requests )
    def close( self ): self.shutdown(); self.server_close()

class stream:
    '''mock websocketd: sends frames given by function of request path'''
    def __init__( self, frames ):
        from websockets.sync.server import serve
        self.requests = []
        def handle( socket ):
            self.requests.append( socket.request.path )
            for f in frames( socket.request.path ): socket.send( f ); time.sleep( 0.02 )
        self.server = serve( handle, '127.0.0.1', 0 )
        self.port = self.server.socket.getsockname()[1]
        threading.Thread( target=self.server.serve_forever, daemon=True ).start()

    def close( self ): self.server.shutdown()
