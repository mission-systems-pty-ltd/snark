// per-browser preferences; key prefix does not contain name or path of the page, so that renaming or moving it loses nothing
const prefix = 'snark.web.frontend.';

export function read( key, otherwise )
{
    try { return JSON.parse( localStorage.getItem( prefix + key ) ) ?? otherwise; } catch { return otherwise; }
}

export function write( key, value )
{
    try { localStorage.setItem( prefix + key, JSON.stringify( value ) ); return true; } catch { return false; } // e.g. private window: carry on without
}

export function forget( condition )
{
    try { for( const k of Object.keys( localStorage ) ) { if( k.startsWith( prefix ) && condition( k.slice( prefix.length ) ) ) { localStorage.removeItem( k ); } } } catch {}
}

const defaults = { poll_when_hidden: true, keep_last: true, autosave: false, remember_values: false, alert_beep: false, theme: 'dark' };

export const preferences = new Proxy( { ...defaults, ...read( 'preferences', {} ) },
{
    set( target, key, value ) { target[ key ] = value; write( 'preferences', target ); return true; }
} );

export function last_config()
{
    let old = null;
    try { old = localStorage.getItem( 'feeds.config_file' ); } catch {} // left by web/feeds
    return read( 'config_file', old );
}

export const save_last_config = file => write( 'config_file', file );
