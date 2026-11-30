// saved layouts: storage, file format; no dom
// state: { desktop, phone: { path: { x, y, width, height } }, settings: { path: { view, auto, interval: { value, base } } } }
// base: value in frontend.json when the setting was changed; if frontend.json has changed since, it wins
import { read, write } from './preferences.js';

export const default_name = 'default';
export const file_type = 'snark-web-layout';
const version = 1;
const limit = 100000; // cells or pixels, just to be sane

const is_object = v => typeof v == 'object' && v !== null && !Array.isArray( v );
const is_size = v => Number.isFinite( v ) && v > 0 && v < limit;
const is_position = v => Number.isFinite( v ) && v >= 0 && v < limit;
const valid = { // order matters: states are compared as json
    view: v => [ 'show', 'compact', 'hide' ].includes( v ),
    auto: v => typeof v == 'boolean',
    interval: v => Number.isFinite( v ) && v >= 0
};

export const empty = () => ( { desktop: {}, phone: {}, settings: {} } );

const each = ( o, f ) => Object.fromEntries( Object.entries( is_object( o ) ? o : {} ).map( ( [ k, v ] ) => [ k, is_object( v ) ? f( v ) : {} ] ).filter( ( [ , v ] ) => Object.keys( v ).length > 0 ) );

const clean_position = p => ( {
    ...( is_position( p.x ) && is_position( p.y ) ? { x: p.x, y: p.y } : {} ),
    ...( is_size( p.width ) ? { width: p.width } : {} ),
    ...( is_size( p.height ) ? { height: p.height } : {} ) } );

const clean_settings = s => Object.fromEntries( Object.keys( valid ).filter( k => is_object( s[k] ) && valid[k]( s[k].value ) && 'base' in s[k] ).map( k => [ k, { value: s[k].value, base: s[k].base } ] ) );

// anything -> state; what makes no sense is dropped: files may be edited by hand
export const clean = data => ( { desktop: each( data?.desktop, clean_position ), phone: each( data?.phone, clean_position ), settings: each( data?.settings, clean_settings ) } );

export const differences = ( baseline, current ) => Object.fromEntries( Object.keys( valid ).filter( k => k in baseline && baseline[k] !== current[k] ).map( k => [ k, { value: current[k], base: baseline[k] } ] ) );

// ---------- browser storage ----------

const key = file => `layouts[${ file }]`;

export function read_all( file ) // { current, layouts: [ { name, state } ] }
{
    const all = read( key( file ), null );
    if( Array.isArray( all?.layouts ) )
    {
        return { current: String( all.current ), layouts: all.layouts.filter( l => typeof l?.name == 'string' ).map( l => ( { name: l.name, state: clean( l.state ) } ) ) };
    }
    const old = read( `layout[${ file }]`, null ); // the only layout, saved before there were names
    return { current: default_name, layouts: old ? [ { name: default_name, state: clean( old ) } ] : [] };
}

export function update_all( file, change ) // always reread: there may be other tabs; false, if not saved
{
    const all = read_all( file );
    change( all );
    return write( key( file ), all );
}

export const find = ( all, name ) => all.layouts.find( l => l.name === name );

export function put( all, name, state )
{
    const l = find( all, name );
    if( l ) { l.state = state; } else { all.layouts.push( { name, state } ); }
}

// ---------- files ----------

export function shared_url( file, origin ) // not *.json: otherwise it would be listed among configs; null: config from another server
{
    const path = file.split( /[?#]/ )[0];
    try { return new URL( path, origin ).origin == new URL( origin ).origin ? `${ path }.layout` : null; } catch { return null; }
}

export function file_name( file, name )
{
    const stem = file.split( /[?#]/ )[0].split( '/' ).pop();
    return name == default_name ? `${ stem }.layout` : `${ stem }.${ name.replace( /[^\p{L}\p{N}._-]+/gu, '-' ) }.layout`;
}

export const to_text = ( file, name, state ) => JSON.stringify( { type: file_type, version, config: file, name, ...state }, null, 4 ) + '\n';

export function from_text( text ) // { config, state }; throws, if not a layout
{
    let data;
    try { data = JSON.parse( text ); } catch( e ) { throw new Error( `not json: ${ e.message }` ); }
    if( data?.type !== file_type ) { throw new Error( `not a layout file: expected type "${ file_type }"` ); }
    if( data.version !== version ) { throw new Error( `expected layout version ${ version }, got: ${ JSON.stringify( data.version ) }` ); }
    return { config: String( data.config ?? '' ), state: clean( data ) };
}
