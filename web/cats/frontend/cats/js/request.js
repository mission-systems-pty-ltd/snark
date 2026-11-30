// http requests: polls are limited per server, commands are never limited, queued, or resent

export const max_polls_per_server = 4; // browsers allow about 6 connections per server; leave some for commands

// same encoding as html forms: application/x-www-form-urlencoded
export const encode = s => encodeURIComponent( String( s ).replace( /\r?\n/g, '\r\n' ) ).replace( /%20/g, '+' );

export const append = ( url, parameters ) => parameters ? url + ( url.includes( '?' ) ? '&' : '?' ) + parameters : url;

export class request_error extends Error
{
    constructor( message, replied, status = 0 ) { super( message ); this.replied = replied; this.status = status; } // replied: server has sent some response

    get lost() { return !this.replied || [ 502, 503, 504 ].includes( this.status ); } // connection lost, possibly behind a proxy; otherwise: command failed
}

export function get( url, timeout = 0 ) // xhr rather than fetch: honours charset of the response
{
    return new Promise( ( resolve, reject ) =>
    {
        const xhr = new XMLHttpRequest();
        xhr.open( 'GET', url );
        xhr.responseType = 'text';
        xhr.timeout = timeout;
        xhr.onload = () => xhr.status >= 200 && xhr.status < 300 ? resolve( xhr.responseText ) : reject( new request_error( xhr.statusText.trim() || `http status ${ xhr.status }`, true, xhr.status ) );
        xhr.onerror = () => reject( new request_error( 'connection failed', false ) );
        xhr.onabort = () => reject( new request_error( 'aborted by browser', false ) ); // happens: without it the feed would wait forever
        xhr.ontimeout = () => reject( new request_error( 'timed out', false ) );
        xhr.send();
    } );
}

export async function get_again( url ) // for files, never for commands: ask again, if there was no reply
{
    for( const delay of [ 100, 500 ] )
    {
        try { return await get( url ); }
        catch( e ) { if( e.replied ) { throw e; } }
        await new Promise( resolve => setTimeout( resolve, delay ) );
    }
    return get( url );
}

export class poll_queue
{
    #servers = new Map(); // origin -> { active, waiting }
    #limit;

    constructor( limit = max_polls_per_server ) { this.#limit = limit; }

    async run( url, job ) // job: function returning promise
    {
        let origin;
        try { origin = new URL( url, globalThis.document?.baseURI ).origin; } catch { origin = ''; }
        if( !this.#servers.has( origin ) ) { this.#servers.set( origin, { active: 0, waiting: [] } ); }
        const server = this.#servers.get( origin );
        if( server.active < this.#limit ) { ++server.active; }
        else { await new Promise( resolve => server.waiting.push( resolve ) ); } // slot is handed over by a finished job
        try { return await job(); }
        finally { const next = server.waiting.shift(); if( next ) { next(); } else { --server.active; } }
    }
}

export const polls = new poll_queue();
