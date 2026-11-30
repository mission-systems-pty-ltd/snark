// images as data uris over websocket; not polled
import { panel, ago } from '../feed.js';
import { grid } from '../grid.js';
import { sizable } from '../sizable.js';
import { enlarge } from './image.js';

export class stream_feed extends panel
{
    #socket = null;
    #count = 0; // frames requested, 0: no limit

    constructor( path, config, context )
    {
        super( path );
        this.config = config;
        this.context = context;
        this.updated = null;
        this.lost = false;
        this.refresh_button = this.button( '⟳', 'refresh (shift+click: start/stop)', event => event.shiftKey ? this.set_auto( !this.running ) : this.refresh() );
        this.refresh_button.classList.add( 'refresh' );
        this.button( '⚙', 'settings', () => context.on_settings( this ) );
        this.button( '×', 'close', () => this.set_view( 'hide' ) );
        this.time = document.createElement( 'time' );
        this.time.className = 'time';
        this.output = document.createElement( 'div' );
        this.output.className = 'output';
        this.frame = document.createElement( 'div' );
        this.frame.className = 'frame';
        this.output.append( this.frame );
        this.body.append( this.time, this.output );
        this.image = new Image();
        this.image.alt = path;
        this.image.draggable = false;
        this.image.hidden = true;
        this.image.addEventListener( 'load', () => { this.image.hidden = false; this.grid.resize( this.image.naturalWidth, this.image.naturalHeight ); } );
        this.frame.append( this.image );
        this.grid = new grid( this.frame, config.grid );
        this.grid.canvas.hidden = true;
        this.sizable = new sizable( this.frame );
        if( context.is_mobile ) { this.frame.addEventListener( 'click', () => enlarge( this.image.src ) ); }
        this.show_state();
    }

    get is_stream() { return true; }
    get is_open() { return this.#socket?.readyState === WebSocket.OPEN; }
    get running() { return this.#socket !== null && this.#count == 0; }

    #open( count = 0 )
    {
        this.#close();
        this.#count = count;
        this.frames = 0;
        let socket;
        try { socket = new WebSocket( this.config.url + ( count > 0 ? `${ this.config.url.includes( '?' ) ? '&' : '?' }count=${ count }` : '' ) ); }
        catch { this.#set_lost( true ); return; }
        this.#socket = socket;
        socket.onopen = () => this.show_state();
        socket.onmessage = event => { if( socket === this.#socket ) { this.#show( event.data ); } };
        socket.onclose = () =>
        {
            if( socket !== this.#socket ) { return; } // stopped or restarted by user
            this.#socket = null;
            if( count == 0 || this.frames == 0 ) { this.#set_lost( true ); }
            this.show_state();
        };
        this.show_state();
    }

    #close()
    {
        const s = this.#socket;
        this.#socket = null;
        s?.close();
    }

    #show( data )
    {
        if( typeof data != 'string' || !data.startsWith( 'data:' ) ) { return; }
        ++this.frames;
        this.updated = Date.now();
        this.image.src = data;
        if( this.lost ) { this.#set_lost( false ); }
        this.show_time();
    }

    #set_lost( on )
    {
        this.lost = on;
        this.element.classList.toggle( 'lost', on );
        this.on_preferences();
    }

    on_preferences()
    {
        if( this.lost && !this.context.preferences.keep_last )
        {
            this.image.hidden = true;
            this.image.removeAttribute( 'src' );
            this.grid.canvas.hidden = true;
        }
        this.show_time();
    }

    start() { if( this.config.stream.autoplay ) { this.#open(); } else { this.#open( 1 ); } } // on load
    launch() { this.skipped = !this.config.show; if( !this.skipped ) { this.start(); } }
    get_settings() { return { view: this.config.show ? 'show' : 'hide' }; }
    apply_settings( { view } ) { if( view != this.get_settings().view ) { this.set_view( view ); } }
    refresh() { if( !this.is_open ) { this.#open( 1 ); } }
    stop() { this.#close(); this.show_state(); }
    set_auto( on ) { if( on ) { this.#open(); } else { this.stop(); } }

    set_view( view ) // compact makes no sense for a stream
    {
        if( view == 'compact' ) { return; }
        this.config.show = view != 'hide';
        if( !this.config.show ) { this.#close(); }
        this.show_state();
        if( this.config.show && this.skipped ) { this.skipped = false; this.start(); }
    }

    set_url( url ) { this.config.url = url; if( this.#socket ) { this.#open( this.#count ); } }
    set_alert() {}
    alert() {}
    on_visible() { this.show_time(); }
    close() { this.#close(); this.element.remove(); }
    set_size( width, height ) { this.sizable.set( width, height ); }
    user_size() { return this.sizable.user_size(); }
    options() { return grid.settings( this.config.grid, () => { if( !this.image.hidden ) { this.grid.draw(); } } ); }

    show_state()
    {
        this.element.hidden = !this.config.show;
        this.element.classList.toggle( 'auto', this.running && this.is_open );
        this.element.classList.toggle( 'idle', !this.#socket && !this.lost );
        this.refresh_button.setAttribute( 'aria-pressed', this.running );
        this.context.on_change( this );
    }

    show_time()
    {
        const t = this.updated === null ? '' : ago( Date.now() - this.updated );
        this.time.textContent = this.lost ? `connection lost${ t ? `; last seen ${ t }` : '' }` : t || ' ';
    }
}
