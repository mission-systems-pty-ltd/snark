// csv and fixed-width binary, formats as in comma
const sizes = { b: 1, ub: 1, w: 2, uw: 2, i: 4, ui: 4, l: 8, ul: 8, c: 1, f: 4, d: 8, t: 8, lt: 12 };

export function parse_format( format ) // e.g. 't,2d,s[4]' -> [ { type, size } ]
{
    return format.split( ',' ).flatMap( f =>
    {
        const string = f.match( /^s\[([0-9]+)\]$/ );
        if( string ) { return [ { type: 's', size: Number( string[1] ) } ]; }
        const match = f.match( /^([0-9]*)([a-z]+)$/ );
        if( !match || !( match[2] in sizes ) ) { throw new Error( `invalid binary format: "${ f }"; expected one of: ${ Object.keys( sizes ) }, s[<size>]` ); }
        return Array.from( { length: match[1] ? Number( match[1] ) : 1 }, () => ( { type: match[2], size: sizes[ match[2] ] } ) );
    } );
}

const readers = {
    b: ( v, i ) => v.getInt8( i ), ub: ( v, i ) => v.getUint8( i ),
    w: ( v, i ) => v.getInt16( i, true ), uw: ( v, i ) => v.getUint16( i, true ),
    i: ( v, i ) => v.getInt32( i, true ), ui: ( v, i ) => v.getUint32( i, true ),
    l: ( v, i ) => Number( v.getBigInt64( i, true ) ), ul: ( v, i ) => Number( v.getBigUint64( i, true ) ),
    f: ( v, i ) => v.getFloat32( i, true ), d: ( v, i ) => v.getFloat64( i, true )
};

// data: text or, if binary format is given, ArrayBuffer -> [ [ longitude, latitude ] ]; stops at the first record without coordinates
export function read_points( data, fields, binary )
{
    const names = fields.split( ',' );
    const x = names.indexOf( 'longitude' ), y = names.indexOf( 'latitude' );
    if( x < 0 || y < 0 ) { throw new Error( `expected fields latitude,longitude; got: "${ fields }"` ); }
    const result = [];
    const add = ( longitude, latitude ) =>
    {
        if( !Number.isFinite( longitude ) || !Number.isFinite( latitude ) ) { return false; }
        result.push( [ longitude, latitude ] );
        return true;
    };
    if( binary )
    {
        const format = parse_format( binary );
        const offsets = [];
        let size = 0;
        for( const f of format ) { offsets.push( size ); size += f.size; }
        for( const i of [ x, y ] ) { if( !( format[i]?.type in readers ) ) { throw new Error( `binary format "${ binary }": field ${ i + 1 } is not a number` ); } }
        const view = new DataView( data );
        const value = ( i, at ) => readers[ format[i].type ]( view, at + offsets[i] );
        for( let at = 0; at + size <= view.byteLength && add( value( x, at ), value( y, at ) ); at += size );
    }
    else
    {
        const number = s => s?.trim() ? Number( s ) : NaN;
        for( const line of data.split( '\n' ) ) { const v = line.split( ',' ); if( !add( number( v[x] ), number( v[y] ) ) ) { break; } }
    }
    return result;
}

export function split_lines( points ) // at antimeridian
{
    const lines = [ [] ];
    points.forEach( ( p, i ) => { if( i > 0 && Math.abs( p[0] - points[ i - 1 ][0] ) >= 180 ) { lines.push( [] ); } lines.at( -1 ).push( p ); } );
    return lines;
}
