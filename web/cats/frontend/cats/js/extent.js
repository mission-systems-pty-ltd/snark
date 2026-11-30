// image extents: [ min x, min y, max x, max y ], y up
import { get_again } from './request.js';

export function world_to_extent( w, width, height ) { return [ w[4], w[5] + w[3] * height, w[4] + w[0] * width, w[5] ]; }

export const parse_extent = ( text, width, height ) => text.includes( ',' ) ? text.trim().split( ',' ).map( Number ) : world_to_extent( text.trim().split( '\n' ).map( Number ), width, height );

export const is_literal = extent => Array.isArray( extent ) || String( extent ).includes( ',' );

export const literal = extent => Array.isArray( extent ) ? extent.map( Number ) : String( extent ).trim().split( ',' ).map( Number );

export async function load_extent( url, width, height ) // csv or world file
{
    const extent = parse_extent( await get_again( url ), width, height );
    if( extent.length < 4 || extent.some( isNaN ) ) { throw new Error( `invalid extent in ${ url }` ); }
    return extent;
}
