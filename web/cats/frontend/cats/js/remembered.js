// form values typed by user, remembered in this browser only, if chosen; not a part of layouts, thus never exported or shared
import { forget, read, write } from './preferences.js';

const prefix = 'values[';
const key = file => `${ prefix }${ file }]`;
const entry = ( o, k ) => Object.hasOwn( o, k ) ? o[k] : undefined;

// value of field in frontend.json, to see whether it has changed since
const base = e => e.tagName == 'SELECT' ? [ ...e.options ].map( o => o.value ).join( '\n' ) : e.type == 'checkbox' ? e.defaultChecked : e.defaultValue;
const value = e => e.type == 'checkbox' ? e.checked : e.value;

export const forget_all = () => forget( k => k.startsWith( prefix ) );

export function remember( file, path, fields )
{
    const all = read( key( file ), {} );
    const values = { ...entry( all, path ) };
    for( const e of fields ) { if( e.name ) { values[ e.name ] = { value: value( e ), base: base( e ) }; } }
    write( key( file ), { ...all, [ path ]: values } );
}

export function restore( file, path, fields ) // returns restored fields that differ from frontend.json
{
    const values = entry( read( key( file ), {} ), path ) ?? {};
    return fields.filter( e =>
    {
        const saved = entry( values, e.name );
        if( !saved || saved.base !== base( e ) ) { return false; }
        const before = value( e );
        if( e.type == 'checkbox' ) { e.checked = saved.value === true; }
        else { e.value = saved.value; }
        return value( e ) !== before;
    } );
}
