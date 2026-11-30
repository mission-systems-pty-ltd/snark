// base class of all polled feeds: panel, polling, forms, alerts
import { append, encode, get, polls } from './request.js';
import { feed_form, parse } from './form.js';

const element = ( tag, class_name, text = '' ) => { const e = document.createElement( tag ); e.className = class_name; e.textContent = text; return e; };

export function ago( milliseconds )
{
    const s = Math.max( 0, Math.round( milliseconds / 1000 ) );
    if( s < 2 ) { return 'just now'; }
    if( s < 60 ) { return `${ s } s ago`; }
    if( s < 3600 ) { return `${ Math.floor( s / 60 ) } min ago`; }
    if( s < 86400 ) { return `${ Math.floor( s / 3600 ) } h ago`; }
    return `${ Math.floor( s / 86400 ) } d ago`;
}

export class panel // also used as it is for feeds that cannot be shown
{
    constructor( path )
    {
        this.path = path;
        this.element = element( 'section', 'panel' );
        this.element.dataset.feed = path;
        this.head = element( 'div', 'head' );
        this.grip = this.button( '⠿', 'move: drag or arrow keys', () => {} );
        this.grip.classList.add( 'grip' );
        this.head.append( element( 'h2', '', path ) );
        this.body = element( 'div', 'body' );
        this.element.append( this.head, this.body );
    }

    button( caption, title, on_click )
    {
        const b = element( 'button', 'icon', caption );
        b.type = 'button';
        b.title = title;
        b.setAttribute( 'aria-label', `${ title }: ${ this.path }` );
        b.addEventListener( 'click', on_click );
        this.head.append( b );
        return b;
    }

    show_error( text ) { this.element.classList.add( 'failed' ); this.body.append( element( 'p', 'error', text ) ); }
}

export class feed extends panel
{
    #pending = false;
    #timer = null;
    #started = 0; // time of the last poll
    #closed = false;
    #skipped = false; // hidden by layout when the page was opened: not requested until shown
    #seen = false; // there are values on the screen to keep, if connection is lost

    constructor( path, config, context ) // context: { timeout, preferences, on_change( feed ), on_alert( feed ), on_settings( feed ) }
    {
        super( path );
        this.config = config;
        this.context = context;
        this.updated = null; // time of the last response
        this.refresh_button = this.button( '⟳', 'refresh (shift+click: auto refresh)', event => event.shiftKey ? this.set_auto( !this.config.refresh.auto ) : this.refresh() );
        this.refresh_button.classList.add( 'refresh' );
        this.button( '⚙', 'settings', () => context.on_settings( this ) );
        this.compact_button = this.button( '–', 'compact', () => this.set_view( this.config.view == 'compact' ? 'show' : 'compact' ) );
        this.button( '×', 'close', () => this.set_view( 'hide' ) );
        this.time = element( 'time', 'time', ' ' );
        this.output = element( 'div', 'output' );
        this.error = element( 'p', 'error' );
        this.error.hidden = true;
        this.body.append( this.time );
        this.problem = element( 'p', 'error' ); // e.g. no background image; unlike error, stays after the next response
        this.problem.hidden = true;
        this.init_form();
        this.body.append( this.output, this.error, this.problem );
        if( config.hint ) { this.#init_hint( config.hint ); }
        this.show_state();
    }

    // ---------- to override ----------

    async request( url, timeout = 0 ) { return get( url, timeout ); } // object with zero length is the same as empty response
    show( data ) {} // data: response or undefined, if failed
    options() { return []; } // settings specific to feed type, see settings.js
    draw() {} // config changed

    // ---------- form ----------

    init_form()
    {
        const { fields, show, names } = parse( this.config.form );
        this.has_buttons = show;
        this.fields = fields;
        if( !this.config.form || Object.keys( fields ).length == 0 ) { return; }
        this.form = new feed_form( fields );
        if( show )
        {
            if( names.length == 0 ) { this.form.add_button( this.config.ok_label ?? 'submit', 'submit', b => this.submit( b ) ); }
            for( const name of names.filter( n => n != 'clear' ) ) { this.form.add_button( name, name, b => this.submit( b, name ) ); }
            if( names.length == 0 || names.includes( 'clear' ) ) { this.form.add_button( 'clear', 'clear', () => this.form.clear(), 'plain' ); }
            this.body.append( this.form.element );
        }
        else
        {
            const details = element( 'details', 'inputs' );
            details.append( element( 'summary', '', 'input fields' ), this.form.element );
            this.body.append( details );
        }
        this.body.style.width = `${ this.config.width ?? 400 }px`;
        this.update_readonly();
    }

    update_readonly() { this.form?.set_readonly( !!( this.config.refresh.auto && !this.config.refresh.allow_input ) ); }

    async submit( button, command )
    {
        if( button.dataset.pending ) { return; } // same button clicked again before reply
        button.dataset.pending = true;
        try
        {
            let url = this.url( command === undefined ? '' : `${ encodeURIComponent( 'web/feeds/command' ) }=${ encodeURIComponent( command ) }` );
            url = append( url, this.form.serialize() ); // yes, form fields twice: published behaviour, see readme.md
            this.form.say( 'waiting for reply...' );
            const data = await this.request( url ); // no timeout: the command may legitimately take long
            if( this.#closed ) { return; }
            this.form.say( '' );
            if( command == 'query' && typeof data == 'string' ) { this.form.fill( data ); }
            this.#done( data, {} );
        }
        catch( e )
        {
            if( this.#closed ) { return; }
            this.#done( undefined, { ok: false, lost: e.lost, alerts: false } );
            this.form.say( e.replied ? `error: ${ e.message }` : `error: ${ e.message }; no reply, command may have run`, true );
            this.element.classList.add( 'failed' );
        }
        finally { delete button.dataset.pending; }
    }

    // ---------- polling ----------

    url( parameters = '' )
    {
        let url = append( this.config.url, `_=${ Date.now() }` );
        url = append( url, parameters );
        return this.form ? append( url, this.form.serialize() ) : url;
    }

    get pending() { return this.#pending; }

    async poll()
    {
        if( this.#pending || this.#closed ) { return; }
        this.#pending = true;
        this.#started = Date.now();
        this.element.classList.add( 'pending' );
        let data, ok = true, lost = false, url = this.config.url;
        const request = () => { url = this.config.url; return this.request( this.url(), this.context.timeout ); };
        try { data = await polls.run( url, () => this.#closed ? undefined : request() ); }
        catch( e ) { ok = false; lost = !!e.lost; }
        this.#pending = false;
        this.element.classList.remove( 'pending' );
        if( this.#closed ) { return; }
        if( url !== this.config.url && this.config.refresh.auto ) { this.poll(); return; } // changed by user meanwhile
        try { this.#done( data, { ok, lost } ); }
        finally { if( this.#timer !== null && !( this.config.refresh.interval > 0 ) ) { this.#schedule( ok ? 0 : 1000 ); } }
    }

    #done( data, { ok = true, lost = false, alerts = true } ) // alerts: failed submit shows an error, but does not raise alert
    {
        alerts &&= this.config.alert;
        const keep = lost && this.#seen && this.context.preferences.keep_last;
        this.set_lost( lost );
        if( ok ) { this.#seen = true; }
        if( !keep ) { this.updated = Date.now(); } // otherwise: time of the values on the screen
        if( this.has_buttons && ok ) { this.form?.say( '' ); }
        this.element.classList.remove( 'failed' );
        if( alerts && ok ) { this.alert( !data || data.length === 0 ); } // before show, which may have its own idea of alert
        if( !keep ) { this.#show( data ); if( lost ) { this.#seen = false; } }
        if( alerts && !ok ) { this.alert( true ); }
        this.show_time();
    }

    #show( data )
    {
        this.error.hidden = true;
        try { this.show( data ); }
        catch( e ) { this.error.textContent = `error: ${ e.message }`; this.error.hidden = false; this.element.classList.add( 'failed' ); }
    }

    say_problem( text ) { this.problem.textContent = text; this.problem.hidden = !text; }

    set_lost( on ) { this.lost = on; this.element.classList.toggle( 'lost', on ); }

    on_preferences()
    {
        if( this.lost && this.#seen && !this.context.preferences.keep_last ) { this.#seen = false; this.#show( undefined ); }
        this.show_time();
    }

    #allowed() { return !document.hidden || this.context.preferences.poll_when_hidden; }

    #schedule( delay ) // interval 0: as soon as possible, i.e. as soon as the previous poll is done
    {
        clearTimeout( this.#timer );
        this.#timer = setTimeout( () => { if( this.#allowed() ) { this.poll(); } else { this.#schedule( 1000 ); } }, delay );
    }

    #stop() { clearInterval( this.#timer ); clearTimeout( this.#timer ); this.#timer = null; }

    #start()
    {
        this.#stop();
        if( this.config.refresh.interval > 0 ) { this.#timer = setInterval( () => { if( this.#allowed() ) { this.poll(); } }, this.config.refresh.interval * 1000 ); }
        else { this.#schedule( 0 ); }
    }

    refresh() // feeds with buttons are requested only by pressing a button, unless auto
    {
        if( this.has_buttons && !this.config.refresh.auto ) { return; }
        this.#stop();
        this.poll();
        if( this.config.refresh.auto ) { this.#start(); }
        this.show_state();
    }

    launch() { this.#skipped = this.config.view == 'hide'; if( !this.#skipped ) { this.refresh(); } }

    on_visible() // page was hidden, now it is visible again
    {
        if( this.config.refresh.auto && Date.now() - this.#started >= this.config.refresh.interval * 1000 ) { this.poll(); }
        this.show_time();
    }

    close() { this.#closed = true; this.#stop(); this.element.remove(); }

    // ---------- settings ----------

    get_settings() { return { view: this.config.view, auto: !!this.config.refresh.auto, interval: this.config.refresh.interval }; } // the part saved in layout

    apply_settings( { view, auto, interval } )
    {
        auto &&= view != 'hide';
        if( !auto && this.config.refresh.auto ) { this.set_auto( false ); }
        if( view != this.config.view ) { this.set_view( view ); }
        if( interval !== this.config.refresh.interval ) { this.set_interval( interval ); }
        if( auto && !this.config.refresh.auto ) { this.set_auto( true ); }
    }

    set_auto( on )
    {
        this.config.refresh.auto = on;
        if( on && this.config.view == 'hide' ) { this.set_view( 'show' ); }
        this.update_readonly();
        if( on ) { this.refresh(); } else { this.#stop(); }
        this.show_state();
    }

    set_interval( seconds )
    {
        this.config.refresh.interval = seconds;
        if( this.config.refresh.auto ) { this.refresh(); }
        this.show_state();
    }

    set_url( url )
    {
        this.config.url = url;
        if( this.config.refresh.auto ) { this.refresh(); }
        this.show_state();
    }

    set_view( view )
    {
        this.config.view = view;
        if( view == 'hide' && this.config.refresh.auto ) { this.set_auto( false ); }
        this.show_state();
        if( view != 'hide' && this.#skipped ) { this.#skipped = false; this.refresh(); }
    }

    set_alert( on )
    {
        this.config.alert = on;
        if( !on ) { this.alert( false ); }
        this.show_state();
    }

    // ---------- display ----------

    alert( on )
    {
        this.element.classList.toggle( 'alert', !!on );
        this.context.on_alert( this, !!on );
    }

    show_state()
    {
        const { view, refresh } = this.config;
        this.element.hidden = view == 'hide';
        this.body.hidden = view == 'compact';
        this.compact_button.textContent = view == 'compact' ? '+' : '–';
        this.compact_button.title = view == 'compact' ? 'expand' : 'compact';
        this.compact_button.setAttribute( 'aria-label', `${ this.compact_button.title }: ${ this.path }` );
        this.element.classList.toggle( 'auto', !!refresh.auto );
        this.element.classList.toggle( 'idle', !refresh.auto && !( this.has_buttons && this.form ) );
        this.refresh_button.setAttribute( 'aria-pressed', !!refresh.auto );
        this.context.on_change( this );
    }

    show_time()
    {
        if( this.updated === null ) { return; }
        const t = ago( Date.now() - this.updated );
        this.time.textContent = !this.lost ? t : this.#seen ? `connection lost; last seen ${ t }` : `connection lost; ${ t }`;
        this.time.title = new Date( this.updated ).toString();
        this.time.dateTime = new Date( this.updated ).toISOString();
    }

    #init_hint( html )
    {
        const hint = element( 'div', 'hint' );
        hint.innerHTML = html;
        this.body.insertBefore( hint, this.output );
    }
}

export const set_html = ( e, html ) => // scripts in html are run: historical behaviour, backend output is trusted
{
    const range = document.createRange();
    range.selectNodeContents( e );
    e.replaceChildren( range.createContextualFragment( html ) );
};
