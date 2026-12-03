import pathlib, signal, sys
import pytest

here = pathlib.Path( __file__ ).resolve().parent
sys.path[:0] = [ str( here ), str( here / 'compatibility' ), str( here / 'doc' ) ]
pytest.register_assert_rewrite( 'check' )
import driver, servers

signal.signal( signal.SIGTERM, signal.default_int_handler ) # timed out in comma-test-run: close browsers rather than leave them running

@pytest.fixture( scope='session', params=[ 'chrome', 'firefox' ] )
def browser( request ):
    if driver.connect is None: pytest.skip( 'python websockets not found; to install run: sudo apt install python3-websockets' )
    if driver.find( request.param ) is None: pytest.skip( f'{request.param} not found' )
    b = driver.start( request.param )
    yield b
    b.close()

@pytest.fixture( scope='session' )
def session_site():
    s = servers.site( here.parent / 'frontend' )
    yield s
    s.close()

@pytest.fixture
def site( session_site ):
    for f in ( session_site.directory / 'config' ).iterdir(): f.unlink()
    return session_site

@pytest.fixture( scope='session' )
def session_backend():
    b = servers.backend()
    yield b
    b.close()

@pytest.fixture
def backend( session_backend, clean_storage ): # clean_storage first: requests of the previous test must not be recorded
    session_backend.reset()
    return session_backend

@pytest.fixture( autouse=True )
def clean_storage( request ): # browser session is shared by tests
    if 'browser' not in request.fixturenames: return
    b, s = request.getfixturevalue( 'browser' ), request.getfixturevalue( 'session_site' )
    b.open( s.url( 'cats/icon.svg' ) ) # same origin, no scripts: stops polling of the previous test
    b.eval( 'localStorage.clear()' )

# compatibility for pytest 3.3.2, which doesn't have the tmp_path or tmp_path_factory fixtures
if not hasattr( pytest, 'TempPathFactory' ):
    @pytest.fixture
    def tmp_path( tmpdir ):
        return pathlib.Path( str( tmpdir ))

    @pytest.fixture( scope='session' )
    def tmp_path_factory( tmpdir_factory ):
        class factory:
            @staticmethod
            def mktemp( basename, numbered=True ):
                return pathlib.Path( str( tmpdir_factory.mktemp( basename, numbered=numbered )))
            @staticmethod
            def getbasetemp():
                return pathlib.Path( str( tmpdir_factory.getbasetemp() ))
        return factory
