// positions of panels: grid of cells, drag and drop; a panel stays where it is put, panels in its way move down
import { clean, default_name, differences, empty, find, put, read_all, update_all } from './saved.js';

export const cell = 20; // pixels
const gap = 10; // pixels, minimum
const overlap = ( a, b ) => a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h;
const bottom = boxes => Math.max( 0, ...boxes.map( b => b.y + b.h ) );

// items: [ { id, w, h, x, y } ] in cells, x and y are undefined, if never placed; first: id of item that others give way to
export function arrange( items, columns, first )
{
    const done = [];
    const put = ( item, x, y ) =>
    {
        const box = { id: item.id, x: Math.max( 0, Math.min( x, columns - item.w ) ), y: Math.max( 0, y ), w: item.w, h: item.h };
        for( let other; other = done.find( d => overlap( d, box ) ); ) { box.y = other.y + other.h; }
        done.push( box );
    };
    const placed = items.filter( i => i.x !== undefined ).sort( ( a, b ) => ( b.id === first ) - ( a.id === first ) || a.y - b.y || a.x - b.x );
    for( const i of placed ) { put( i, i.x, i.y ); }
    let x = 0, y = bottom( done ), height = 0; // the rest: in rows below
    for( const i of items.filter( i => i.x === undefined ) )
    {
        if( x > 0 && x + i.w > columns ) { x = 0; y += height; height = 0; }
        put( i, x, y );
        x += i.w;
        height = Math.max( height, i.h );
    }
    return done;
}

export class layout
{
    #panels = [];
    #state = empty(); // x, y: cells; width, height: pixels, if resized by user; see saved.js
    #pristine = false; // after reset: same as shared or frontend.json
    #applying = false;
    #drag = null;
    #boxes = [];
    #phone = matchMedia( '(max-width: 600px)' );
    #observer = new ResizeObserver( () => this.update() );

    constructor( container, on_change )
    {
        this.container = container;
        this.on_change = on_change;
        this.changed = false; // unsaved changes
        this.file = null;
        this.name = default_name;
        this.shared = null; // default layout from web server, if any
        this.save_failed = false;
        this.undo_state = null; // what was before reset or import: { state, changed, pristine, what }
        this.placeholder = document.createElement( 'div' );
        this.placeholder.className = 'placeholder';
        this.container.addEventListener( 'pointerdown', e => this.#on_down( e ) );
        this.container.addEventListener( 'pointermove', e => this.#on_move( e ) );
        this.container.addEventListener( 'pointerup', e => this.#on_up( e ) );
        this.container.addEventListener( 'pointercancel', e => this.#finish( false ) );
        this.container.addEventListener( 'keydown', e => this.#on_key( e ) );
        document.addEventListener( 'keydown', e => { if( e.key == 'Escape' ) { this.#finish( false ); } } );
        document.addEventListener( 'pointerup', () => this.#check_sizes() );
        this.#phone.addEventListener( 'change', () => { this.#finish( false ); this.#apply_sizes(); this.update(); } );
    }

    get #positions() { return this.#state[ this.#phone.matches ? 'phone' : 'desktop' ]; }

    // ---------- load, save ----------

    load( file, panels, shared = null )
    {
        this.#finish( false );
        this.#observer.disconnect();
        this.file = file;
        this.shared = shared;
        this.#panels = panels;
        this.baselines = new Map( panels.filter( p => p.get_settings ).map( p => [ p, p.get_settings() ] ) );
        const { current } = read_all( file );
        this.name = default_name;
        this.name = this.names.includes( current ) ? current : default_name;
        this.container.replaceChildren( ...panels.map( p => p.element ) );
        this.#observer.observe( this.container );
        for( const p of panels ) { this.#observer.observe( p.element ); }
        this.#load_state();
    }

    get names() { return [ ...new Set( [ default_name, ...read_all( this.file ).layouts.map( l => l.name ), this.name ] ) ]; } // current one may have been deleted in another tab

    get state() { return structuredClone( this.#state ); }

    #load_state() // discards unsaved changes
    {
        this.undo_state = null;
        this.changed = false;
        this.#pristine = false;
        const saved = find( read_all( this.file ), this.name )?.state;
        this.#apply( saved ?? ( this.name == default_name ? this.#default() : empty() ) );
        this.on_change();
    }

    #default() { return clean( this.shared ); } // always a copy

    #apply( state ) // returns paths of feeds with settings overridden by frontend.json
    {
        this.#finish( false );
        this.#state = state;
        this.#apply_sizes();
        const overridden = this.#apply_settings();
        this.update();
        return overridden;
    }

    #update_saved( change )
    {
        this.save_failed = !update_all( this.file, change );
        return !this.save_failed;
    }

    save()
    {
        const ok = this.#update_saved( all =>
        {
            if( this.#pristine && this.name == default_name ) { all.layouts = all.layouts.filter( l => l.name != default_name ); } // to follow later changes of shared layout
            else { put( all, this.name, this.#state ); }
            all.current = this.name;
        } );
        if( ok ) { this.changed = false; this.undo_state = null; }
        this.on_change();
    }

    save_as( name )
    {
        if( !this.#update_saved( all => { put( all, name, this.#state ); all.current = name; } ) ) { this.on_change(); return; }
        this.name = name;
        this.changed = false;
        this.#pristine = false;
        this.undo_state = null;
        this.on_change();
    }

    select( name )
    {
        this.name = name;
        this.#update_saved( all => { all.current = name; } );
        this.#load_state();
    }

    rename( name ) // unsaved changes stay unsaved
    {
        const ok = this.#update_saved( all =>
        {
            const l = find( all, this.name );
            if( l ) { l.name = name; } else { put( all, name, this.#state ); } // deleted in another tab
            all.current = name;
        } );
        if( ok ) { this.name = name; }
        this.on_change();
    }

    remove()
    {
        const ok = this.#update_saved( all => { all.layouts = all.layouts.filter( l => l.name != this.name ); all.current = default_name; } );
        if( !ok ) { this.on_change(); return; }
        this.name = default_name;
        this.#load_state();
    }

    #replace( state, what, pristine ) // nothing is lost until save
    {
        this.undo_state = { state: this.#state, changed: this.changed, pristine: this.#pristine, what };
        const overridden = this.#apply( state );
        this.#pristine = pristine;
        this.changed = true;
        this.on_change();
        return overridden;
    }

    reset() { this.#replace( this.#default(), 'reset', true ); } // back to shared layout, if any, and frontend.json

    load_imported( state ) // returns what does not match
    {
        const overridden = this.#replace( clean( state ), 'import', false );
        const paths = new Set( [ 'desktop', 'phone', 'settings' ].flatMap( k => Object.keys( state[k] ) ) );
        return { unknown: [ ...paths ].filter( p => !this.#panels.some( q => q.path == p ) ), overridden };
    }

    undo() // of reset or import
    {
        if( !this.undo_state ) { return; }
        const { state, changed, pristine } = this.undo_state;
        this.undo_state = null;
        this.#apply( state );
        this.changed = changed;
        this.#pristine = pristine;
        this.on_change();
    }

    #touch() { this.changed = true; this.#pristine = false; this.update(); this.on_change(); }

    // ---------- settings of feeds ----------

    #apply_settings()
    {
        const overridden = [];
        const { settings } = this.#state;
        this.#applying = true;
        try
        {
            for( const [ p, baseline ] of this.baselines )
            {
                const saved = Object.hasOwn( settings, p.path ) ? settings[ p.path ] : {};
                const wanted = { ...baseline };
                for( const key in saved )
                {
                    if( key in baseline && saved[ key ].base === baseline[ key ] ) { wanted[ key ] = saved[ key ].value; }
                    else { delete saved[ key ]; overridden.push( p.path ); } // frontend.json wins
                }
                p.apply_settings( wanted );
            }
        }
        finally { this.#applying = false; }
        return [ ...new Set( overridden ) ];
    }

    note_settings( panel ) // feed has changed
    {
        if( this.#applying || !this.baselines?.has( panel ) ) { return; }
        const now = differences( this.baselines.get( panel ), panel.get_settings() );
        const { settings } = this.#state;
        const before = Object.hasOwn( settings, panel.path ) ? settings[ panel.path ] : {};
        if( JSON.stringify( now ) == JSON.stringify( before ) ) { return; }
        if( Object.keys( now ).length > 0 ) { settings[ panel.path ] = now; } else { delete settings[ panel.path ]; }
        this.undo_state = null;
        this.#touch();
    }

    // ---------- sizes ----------

    #apply_sizes() { for( const p of this.#panels ) { p.set_size?.( this.#positions[ p.path ]?.width, this.#positions[ p.path ]?.height ); } }

    #check_sizes() // css resize has no event of its own
    {
        let changed = false;
        for( const p of this.#panels )
        {
            const size = p.user_size?.();
            if( !size ) { continue; }
            this.#positions[ p.path ] = { ...this.#positions[ p.path ], ...size };
            changed = true;
        }
        if( changed ) { this.undo_state = null; this.#touch(); }
    }

    // ---------- display ----------

    get #visible() { return this.#panels.filter( p => !p.element.hidden ); }

    get #columns() { return Math.max( 1, Math.floor( ( this.container.clientWidth + gap ) / cell ) ); }

    #items( override = {} )
    {
        return this.#visible.map( p => ( {
            id: p.path,
            w: Math.ceil( ( p.element.offsetWidth + gap ) / cell ),
            h: Math.ceil( ( p.element.offsetHeight + gap ) / cell ),
            x: ( override[ p.path ] ?? this.#positions[ p.path ] )?.x,
            y: ( override[ p.path ] ?? this.#positions[ p.path ] )?.y } ) );
    }

    #compute( override, first )
    {
        const items = this.#items( override );
        if( !this.#phone.matches ) { return arrange( items, this.#columns, first ); }
        const order = items.map( ( item, i ) => ( { ...item, x: 0, rank: item.y ?? 1e9 + i } ) ).sort( ( a, b ) => a.rank - b.rank ); // phone: one column
        let y = 0;
        for( const i of order ) { i.y = y; y += i.h; }
        return order;
    }

    update()
    {
        if( !this.container.clientWidth ) { return; }
        this.#boxes = this.#drag?.active ? this.#compute( this.#drag.override, this.#drag.path ) : this.#compute();
        for( const b of this.#boxes )
        {
            const e = this.#panels.find( p => p.path == b.id ).element;
            const dragged = this.#drag?.active && this.#drag.path == b.id;
            const target = dragged ? this.placeholder : e;
            if( dragged ) { this.placeholder.style.width = `${ e.offsetWidth }px`; this.placeholder.style.height = `${ e.offsetHeight }px`; }
            target.style.left = `${ b.x * cell }px`;
            target.style.top = `${ b.y * cell }px`;
        }
        this.container.style.height = `${ bottom( this.#boxes ) * cell }px`;
    }

    // ---------- drag and drop ----------

    #on_down( event )
    {
        if( event.button != 0 || this.#drag ) { return; }
        const head = event.target.closest( '.head' );
        const on_grip = event.target.closest( '.grip' );
        if( !head || ( !on_grip && ( event.pointerType != 'mouse' || event.target.closest( 'button' ) ) ) ) { return; } // touch: grip only, otherwise page could not be scrolled
        const panel = this.#panels.find( p => p.head === head );
        if( !panel ) { return; }
        const r = panel.element.getBoundingClientRect();
        this.#drag = { path: panel.path, panel, head, pointer: event.pointerId, x: event.clientX, y: event.clientY, dx: event.clientX - r.left, dy: event.clientY - r.top, active: false };
        if( event.pointerType == 'mouse' && !on_grip ) { event.preventDefault(); document.activeElement?.blur?.(); }
    }

    #begin()
    {
        const d = this.#drag;
        d.active = true;
        d.before = Object.fromEntries( this.#boxes.map( b => [ b.id, { x: b.x, y: b.y } ] ) );
        d.override = Object.fromEntries( this.#boxes.map( b => [ b.id, { x: this.#positions[ b.id ]?.x ?? b.x, y: this.#positions[ b.id ]?.y ?? b.y } ] ) );
        if( this.#phone.matches ) { this.#boxes.forEach( ( b, i ) => { d.override[ b.id ] = { x: 0, y: i }; } ); }
        try { d.head.setPointerCapture( d.pointer ); } catch {}
        d.panel.element.classList.add( 'dragged' );
        this.container.append( this.placeholder );
        this.container.classList.add( 'dragging' );
        d.scroll = setInterval( () => this.#scroll(), 16 );
    }

    #on_move( event )
    {
        const d = this.#drag;
        if( !d || event.pointerId != d.pointer ) { return; }
        if( !d.active && Math.hypot( event.clientX - d.x, event.clientY - d.y ) < 5 ) { return; }
        if( !d.active ) { this.#begin(); }
        d.x = event.clientX;
        d.y = event.clientY;
        this.#follow();
    }

    #follow()
    {
        const d = this.#drag;
        const r = this.container.getBoundingClientRect();
        const left = d.x - d.dx - r.left, top = d.y - d.dy - r.top;
        d.panel.element.style.left = `${ left }px`;
        d.panel.element.style.top = `${ top }px`;
        d.override[ d.path ] = this.#phone.matches ? this.#rank( top ) : { x: Math.max( 0, Math.round( left / cell ) ), y: Math.max( 0, Math.round( top / cell ) ) };
        this.update();
    }

    #rank( top ) // phone: position in the column
    {
        const others = this.#items( this.#drag.override ).filter( i => i.id != this.#drag.path ).sort( ( a, b ) => a.y - b.y );
        let y = 0, rank = -1;
        for( const o of others ) { if( top / cell < y + o.h / 2 ) { break; } rank = o.y; y += o.h; }
        return { x: 0, y: rank + 0.5 };
    }

    #scroll() // near the edge of the window
    {
        const edge = 50, speed = 12, y = this.#drag.y;
        const by = y < edge + 50 ? -speed : y > innerHeight - edge ? speed : 0;
        if( by < 0 && scrollY <= 0 ) { return; }
        if( by ) { if( by > 0 ) { this.container.style.height = `${ Math.max( this.container.offsetHeight, this.#drag.y + scrollY ) }px`; } scrollBy( 0, by ); this.#follow(); }
    }

    #on_up( event ) { if( this.#drag && event.pointerId == this.#drag.pointer ) { this.#finish( true ); } }

    #finish( accept )
    {
        const d = this.#drag;
        if( !d ) { return; }
        this.#drag = null;
        if( !d.active ) { return; }
        clearInterval( d.scroll );
        const boxes = this.#compute( d.override, d.path );
        d.panel.element.classList.remove( 'dragged' );
        this.placeholder.remove();
        this.container.classList.remove( 'dragging' );
        if( accept ) { this.#accept( boxes, d.path, d.before ); } else { this.update(); }
    }

    #accept( boxes, path, before ) // a panel pushed down only for now, e.g. by a panel grown for a while, keeps its own position
    {
        boxes.forEach( ( b, i ) =>
        {
            const old = this.#positions[ b.id ];
            const moved = b.id == path || !before[ b.id ] || before[ b.id ].x != b.x || before[ b.id ].y != b.y;
            if( this.#phone.matches ) { this.#positions[ b.id ] = { ...old, x: 0, y: i }; }
            else if( old?.x === undefined || moved ) { this.#positions[ b.id ] = { ...old, x: b.x, y: b.y }; }
        } );
        this.undo_state = null;
        this.#touch();
    }

    #on_key( event ) // arrow keys on the grip
    {
        const step = { ArrowLeft: [ -1, 0 ], ArrowRight: [ 1, 0 ], ArrowUp: [ 0, -1 ], ArrowDown: [ 0, 1 ] }[ event.key ];
        const grip = event.target.closest( '.grip' );
        if( !step || !grip || this.#drag ) { return; }
        event.preventDefault();
        const panel = this.#panels.find( p => p.element.contains( grip ) );
        const index = this.#boxes.findIndex( b => b.id == panel.path );
        if( index < 0 ) { return; }
        const before = Object.fromEntries( this.#boxes.map( b => [ b.id, { x: b.x, y: b.y } ] ) );
        const override = Object.fromEntries( this.#boxes.map( b => [ b.id, { x: b.x, y: b.y } ] ) );
        if( this.#phone.matches )
        {
            this.#boxes.forEach( ( b, i ) => { override[ b.id ] = { x: 0, y: i }; } );
            override[ panel.path ].y += 1.5 * step[1];
        }
        else { override[ panel.path ] = { x: Math.max( 0, before[ panel.path ].x + step[0] ), y: Math.max( 0, before[ panel.path ].y + step[1] ) }; }
        this.#accept( this.#compute( override, panel.path ), panel.path, before );
    }
}
