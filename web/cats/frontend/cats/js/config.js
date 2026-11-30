// frontend.json semantics: feed enumeration, defaults, urls
// pure functions, no dom; rules and their rationale: see readme.md

export const default_port = 7000;
export const default_timeout = 60000; // milliseconds
export const feed_types = [ 'image', 'text', 'csv', 'csv-table', 'graph', 'stream', 'track', 'map', 'start_stop' ];
export const views = [ 'show', 'compact', 'hide' ];
const grid_types = [ 'image', 'stream', 'track' ];

export class config_error extends Error {}

// host as given in config -> base url of the feeds, always ending with '/'
export function base_url( host, port )
{
    if( !host.startsWith( '/' ) ) // otherwise: path on the server of this page
    {
        if( !/^https?:\/\//.test( host ) ) { host = 'http://' + host; }
        if( !/:[0-9]+/.test( host ) ) { host = host.replace( /^(https?:\/\/[^\/?#]*)/, `$1:${ port }` ); }
    }
    return host.endsWith( '/' ) ? host : host + '/';
}

// feeds of frontend config in their order of appearance as [ path, config ]; arrays are flattened to a[0]/b
export function enumerate( feeds, prefix = '' )
{
    const result = [];
    for( const name in feeds )
    {
        const path = ( prefix ? prefix + '/' : '' ) + name;
        if( Array.isArray( feeds[ name ] ) ) { feeds[ name ].forEach( ( f, i ) => result.push( ...enumerate( f, `${ path }[${ i }]` ) ) ); }
        else { result.push( [ path, feeds[ name ] ] ); }
    }
    return result;
}

function websocket_url( websocket, host, path )
{
    if( !websocket ) { throw new config_error( 'stream feed: please specify websocket or url in frontend configuration' ); }
    host = host.replace( /^https?:\/\//, '' );
    const url = typeof websocket == 'object' ? `ws://${ websocket.host ?? host }:${ websocket.port }/${ websocket.endpoint }` : websocket;
    return url.replace( '${HOST}', () => host ) + `?xpath=${ path }&data_uri=true`;
}

const or = ( options, defaults ) => // falsy values fall back to defaults: historical behaviour, existing configs depend on it
{
    const result = { ...options };
    for( const key in defaults ) { result[ key ] = result[ key ] || defaults[ key ]; }
    return result;
};

const if_absent = ( options, defaults ) => ( { ...defaults, ...options } );

function grid_options( options )
{
    const axis = ( o, color ) => or( o, { min: 0, max: 10, step: 1, color } );
    const result = or( options, { axis_width: 2, step_length: 5, x_offset: 0, y_offset: 0 } );
    result.show = options !== undefined;
    result.x = axis( result.x, 'rgba(255, 0, 0, 0.5)' );
    result.y = axis( result.y, 'rgba(0, 255, 0, 0.5)' );
    result.grid_lines = if_absent( or( result.grid_lines, { color: 'rgba(100, 100, 100, 0.4)', width: 1 } ), { show: true } );
    result.labels = or( result.labels, { show: false, color: 'rgba(0, 0, 0, 0.9)', font: '18px sans-serif' } );
    return result;
}

function point_options( options ) // common for track and map
{
    const result = or( options, { image: '', extent: '', trail: false, draw_interval: 100, alpha_step: 0, radius: 5, fill: '#3aee23', stroke: '#10a81a' } );
    result.stroke_width = options?.stroke_width === 0 ? 0 : result.stroke_width || 2; // 0: no stroke, as documented
    return result;
}

// feed config with all the defaults filled in; input is not modified
export function with_defaults( path, feed_config, frontend, page_hostname )
{
    const config = structuredClone( feed_config );
    const host = String( frontend.host ?? page_hostname );
    config.type ??= 'image';
    if( !feed_types.includes( config.type ) ) { throw new config_error( `unrecognised feed type: ${ config.type }` ); }
    if( grid_types.includes( config.type ) ) { config.grid = grid_options( config.grid ); }
    if( config.type == 'stream' )
    {
        config.show = true;
        config.stream ??= { autoplay: false };
        config.url ??= websocket_url( frontend.websocket, host, config.xpath || path );
    }
    else
    {
        config.view = 'show';
        config.refresh ??= {};
        if( !( 'auto' in config.refresh ) ) { config.refresh.auto = 'interval' in config.refresh && config.refresh.interval > 0; }
        if( !( 'interval' in config.refresh ) ) { config.refresh.interval = 2; }
        if( !( 'url' in config ) ) { config.url = base_url( host, frontend.port ?? default_port ) + path; }
    }
    switch( config.type )
    {
        case 'text':
            config.text = if_absent( config.text, { show_items: 1 } );
            break;
        case 'csv':
        case 'csv-table':
            config.csv = if_absent( config.csv, { show_items: 1, fields: '', min: '', max: '', threshold_alert: false } );
            config.csv = or( config.csv, { min_color: 'orange', max_color: 'red' } );
            break;
        case 'graph':
            config.graph = if_absent( config.graph, { min: 0, max: 100, thresholds: [] } );
            config.graph.thresholds.sort( ( a, b ) => a.value - b.value );
            break;
        case 'track':
            config.track = or( point_options( config.track ), { scale: 100 } );
            break;
        case 'map':
            config.map = or( point_options( config.map ), { follow: false, bing_maps_key: config.bing_maps_key || frontend.bing_maps_key || '' } );
            if( frontend.tiles !== undefined ) { config.map.tiles ??= frontend.tiles; }
            config.map.imagery_set = config.map.imagery_set || ( config.map.image ? '' : 'Aerial' );
            break;
    }
    if( !( 'alert' in config ) ) { config.alert = true; }
    return config;
}

// frontend config -> { timeout, feeds: [ { path, config } or { path, error } ] }
export function load( frontend, page_hostname )
{
    if( frontend.host === undefined && frontend.port === undefined ) { throw new config_error( 'please specify either host or port in frontend configuration' ); }
    const feeds = enumerate( frontend.feeds ).map( ( [ path, config ] ) =>
    {
        try { return { path, config: with_defaults( path, config, frontend, page_hostname ) }; }
        catch( e ) { return { path, error: e.message }; } // one bad feed must not take down the others
    } );
    return { timeout: frontend.timeout || default_timeout, feeds };
}

// query string -> object; differs from URLSearchParams: '+' is not a space; repeated keys become arrays
export function parse_query( search )
{
    const result = Object.create( null );
    for( const parameter of search.replace( /^\?/, '' ).split( '&' ) )
    {
        const match = parameter.match( /^(.*?)=(.*)$/ );
        if( !match ) { if( parameter ) { result[ parameter ] = undefined; } continue; }
        const key = decodeURIComponent( match[1] );
        const value = decodeURIComponent( match[2] ).replace( /^(["'])(.*)\1$/, '$2' ); // unquote
        result[ key ] = key in result ? [].concat( result[ key ], value ) : value;
    }
    return result;
}

// html of a web server directory listing -> hrefs of json files
export const listed = hrefs => hrefs.filter( href => href && /[.]json$/.test( href ) );

// which config to show first
export function choose( files, requested, last, is_mobile )
{
    if( requested ) { return requested; }
    if( last && files.includes( last ) ) { return last; }
    const name = is_mobile ? 'config/tab.frontend.json' : 'config/web.frontend.json';
    return files.length == 0 || files.includes( name ) ? name : files[0];
}
