// settings: globals and per-feed
import { views } from './config.js';

const make = ( tag, properties = {}, ...children ) => { const e = Object.assign( document.createElement( tag ), properties ); e.append( ...children ); return e; };

function row( caption, input ) { return make( 'label', {}, make( 'span', { textContent: caption } ), input ); }

function checkbox( value, on_change )
{
    const i = make( 'input', { type: 'checkbox', checked: !!value } );
    i.addEventListener( 'change', () => on_change( i.checked ) );
    return i;
}

function input( type, value, on_change, attributes = {} )
{
    const i = make( 'input', { type, value, ...attributes } );
    i.addEventListener( 'change', () => { if( type != 'number' ) { on_change( i.value ); } else if( i.value !== '' && i.checkValidity() ) { on_change( Number( i.value ) ); } } );
    return i;
}

function select( options, value, on_change )
{
    const s = make( 'select', {}, ...options.map( o => make( 'option', { value: o, textContent: o } ) ) );
    s.value = value;
    s.addEventListener( 'change', () => on_change( s.value ) );
    return s;
}

export class settings
{
    #folders = new Map(); // feed -> { folder, update }

    constructor( menu, preferences, on_preferences, commands ) // commands: caption -> function, for layouts
    {
        this.menu = menu;
        this.preferences = preferences;
        this.on_preferences = on_preferences;
        this.feeds = [];
        this.commands = commands;
        this.menu.addEventListener( 'keydown', event => { if( event.key == 'Escape' ) { this.toggle( false ); } } );
        this.toggle_button = document.getElementById( 'menu-toggle' );
        this.toggle_button.addEventListener( 'click', () => this.toggle() );
    }

    toggle( on = this.menu.hidden )
    {
        this.menu.hidden = !on;
        this.toggle_button.setAttribute( 'aria-expanded', on );
        document.body.classList.toggle( 'menu-open', on );
    }

    open( feed )
    {
        this.toggle( true );
        for( const [ f, { folder } ] of this.#folders ) { folder.open = f === feed; }
        this.#folders.get( feed )?.folder.scrollIntoView( { block: 'nearest' } );
    }

    load( feeds )
    {
        this.feeds = feeds;
        this.#folders.clear();
        this.menu.replaceChildren( this.#globals(), ...feeds.map( f => this.#folder( f ) ) );
    }

    disable( captions )
    {
        for( const b of this.menu.querySelectorAll( '.globals button' ) ) { b.disabled = captions.includes( b.textContent ); }
    }

    update( feed ) { this.#folders.get( feed )?.update(); }

    #globals()
    {
        const each = f => () => this.feeds.forEach( f );
        const commands = {
            'refresh': each( f => f.refresh() ),
            'start': each( f => f.set_auto( true ) ),
            'stop': each( f => f.set_auto( false ) ),
            'show': each( f => f.set_view( 'show' ) ),
            'compact': each( f => f.set_view( 'compact' ) ),
            'hide': each( f => f.set_view( 'hide' ) ),
            'enable alerting': each( f => { if( f.config.csv ) { f.config.csv.threshold_alert = true; } f.set_alert( true ); } ),
            'disable alerting': each( f => { if( f.config.csv ) { f.config.csv.threshold_alert = false; } f.set_alert( false ); } ),
            'clear alerts': each( f => f.alert( false ) )
        };
        const buttons = list => Object.entries( list ).map( ( [ caption, f ] ) => { const b = make( 'button', { type: 'button', textContent: caption } ); b.addEventListener( 'click', f ); return b; } );
        const set = key => value => { this.preferences[ key ] = value; this.on_preferences(); };
        return make( 'div', { className: 'globals' }
                   , make( 'div', { className: 'buttons' }, ...buttons( commands ) )
                   , make( 'hr' )
                   , make( 'div', { className: 'buttons' }, ...buttons( this.commands ) )
                   , row( 'poll when tab is hidden', checkbox( this.preferences.poll_when_hidden, set( 'poll_when_hidden' ) ) )
                   , row( 'keep last values when connection is lost', checkbox( this.preferences.keep_last, set( 'keep_last' ) ) )
                   , row( 'autosave layout', checkbox( this.preferences.autosave, set( 'autosave' ) ) )
                   , row( 'remember form values in this browser', checkbox( this.preferences.remember_values, set( 'remember_values' ) ) )
                   , row( 'alert beep', checkbox( this.preferences.alert_beep, set( 'alert_beep' ) ) )
                   , row( 'theme', select( [ 'dark', 'light', 'auto' ], this.preferences.theme, set( 'theme' ) ) ) );
    }

    #folder( feed )
    {
        const c = feed.config;
        const updates = [];
        const add = ( caption, i, refresh ) => { updates.push( () => { if( document.activeElement !== i ) { refresh( i ); } } ); return row( caption, i ); };
        const rows = [ add( 'url', input( 'text', c.url, v => feed.set_url( v ) ), i => { i.value = c.url; } ) ];
        if( feed.is_stream ) { rows.push( add( 'show', checkbox( c.show, v => feed.set_view( v ? 'show' : 'hide' ) ), i => { i.checked = c.show; } ) ); }
        else
        {
            rows.push( add( 'view', select( views, c.view, v => feed.set_view( v ) ), i => { i.value = c.view; } )
                     , add( 'auto refresh', checkbox( c.refresh.auto, v => feed.set_auto( v ) ), i => { i.checked = !!c.refresh.auto; } )
                     , add( 'refresh interval', input( 'number', c.refresh.interval, v => feed.set_interval( v ), { min: 0, step: 'any' } ), i => { i.value = c.refresh.interval; } )
                     , add( 'feed alert', checkbox( c.alert, v => feed.set_alert( v ) ), i => { i.checked = !!c.alert; } ) );
        }
        for( const [ caption, object, key, kind, on_change = () => {} ] of feed.options() ) // kind: 'checkbox', 'text', array of choices, or attributes of number
        {
            const set = v => { object[ key ] = v; on_change( v ); };
            const value = () => object[ key ] ?? '';
            if( kind == 'checkbox' ) { rows.push( add( caption, checkbox( value(), set ), i => { i.checked = !!object[ key ]; } ) ); }
            else
            {
                const i = kind == 'text' ? input( 'text', value(), set ) : Array.isArray( kind ) ? select( kind, value(), set ) : input( 'number', value(), set, { step: 'any', ...kind } );
                rows.push( add( caption, i, i => { i.value = value(); } ) );
            }
        }
        const title = make( 'summary', { textContent: feed.path } );
        const folder = make( 'details', {}, title, ...rows );
        const update = () =>
        {
            updates.forEach( f => f() );
            title.className = feed.element.classList.contains( 'alert' ) ? 'alert' : feed.element.classList.contains( 'auto' ) ? 'auto' : '';
        };
        this.#folders.set( feed, { folder, update } );
        update();
        return folder;
    }
}
