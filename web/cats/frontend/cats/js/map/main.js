// datasets over a map; port of web/feeds/frontend/map.html
import { parse_query } from '../config.js';
import { load_extent } from '../extent.js';
import { load_image } from '../feeds/image.js';
import { default_center, load_ol, tile_layer } from '../ol.js';
import { get, get_again, request_error } from '../request.js';
import { read_points, split_lines } from './csv.js';

const make = ( tag, properties = {}, ...children ) => { const e = Object.assign( document.createElement( tag ), properties ); e.append( ...children ); return e; };
const side = document.getElementById( 'layers' );
const list = make( 'ul' ); // top layer first
const message = make( 'p', { className: 'error', hidden: true } );
const note = make( 'p', { className: 'hint' } );
const layers = []; // { id, options, layer, item }; bottom layer first
let ol, map, base, count = 0;

function say( text ) { message.textContent = text; message.hidden = !text; }

async function get_binary( url )
{
    const r = await fetch( url );
    if( !r.ok ) { throw new request_error( r.statusText || `http status ${ r.status }`, true, r.status ); }
    return r.arrayBuffer();
}

const csv_defaults = { filename: '', fields: '', binary: '', geometry: 'line', fill: 'rgba(255, 255, 255, 0.4)', stroke: '#3399CC', stroke_width: 1.25, radius: 5 };

async function csv_layer( options )
{
    const o = { ...csv_defaults };
    for( const k in options ) { o[k] = options[k] || o[k]; }
    o.geometry = options.geometry || options.shape || 'line';
    const points = read_points( o.binary ? await get_binary( o.filename ) : await get( o.filename ), o.fields, o.binary );
    if( points.length == 0 ) { throw new Error( 'no points' ); }
    const stroke = new ol.style.Stroke( { color: o.stroke, width: Number( o.stroke_width ) || 1.25 } );
    const is_point = o.geometry == 'point';
    const lines = is_point ? [ points ] : split_lines( points );
    const geometry = is_point ? new ol.geom.MultiPoint( points ) : new ol.geom.MultiLineString( lines );
    const feature = new ol.Feature( geometry );
    feature.setStyle( new ol.style.Style( is_point ? { image: new ol.style.Circle( { fill: new ol.style.Fill( { color: o.fill } ), stroke, radius: Number( o.radius ) || 5 } ) } : { stroke } ) );
    geometry.transform( 'EPSG:4326', 'EPSG:3857' );
    const layer = new ol.layer.Vector( { source: new ol.source.Vector( { features: [ feature ] } ) } );
    const extent = geometry.getExtent();
    const center = ol.extent.getCenter( extent );
    if( lines.length > 1 ) { const half = ol.proj.get( 'EPSG:3857' ).getExtent()[2]; center[0] += center[0] >= 0 ? half : -half; } // crosses antimeridian
    return { layer, extent, center, wide: lines.length > 1 };
}

async function image_layer( options )
{
    const image = await load_image( options.image );
    const extent = ol.proj.transformExtent( await load_extent( options.extent || `${ options.image }w`, image.naturalWidth, image.naturalHeight ), 'EPSG:4326', 'EPSG:3857' );
    return { layer: new ol.layer.Image( { source: new ol.source.ImageStatic( { url: image.src, projection: 'EPSG:3857', imageExtent: extent } ) } ), extent, center: ol.extent.getCenter( extent ) };
}

function reorder() // list -> order on the map
{
    layers.sort( ( a, b ) => [ ...list.children ].indexOf( b.item ) - [ ...list.children ].indexOf( a.item ) );
    layers.forEach( ( l, i ) => l.layer?.setZIndex( i + 1 ) );
}

function center_on( l, fit )
{
    if( !l.layer ) { return; }
    const view = map.getView();
    if( fit && !l.wide ) { view.fit( l.extent, { size: map.getSize(), padding: [ 20, 20, 20, 20 ], maxZoom: 40 } ); }
    else { if( fit ) { view.setZoom( 1 ); } view.setCenter( l.center ); }
}

async function add( options )
{
    const is_csv = 'filename' in options;
    if( !is_csv && !( 'image' in options ) ) { say( 'layer: please specify filename or image' ); return; }
    const l = { id: ++count };
    const name = `${ l.id }: ${ is_csv ? options.filename : options.image }`;
    const button = ( caption, title, f ) => { const b = make( 'button', { type: 'button', textContent: caption, title } ); b.setAttribute( 'aria-label', `${ title }: ${ name }` ); b.addEventListener( 'click', f ); return b; };
    const visible = make( 'input', { type: 'checkbox', checked: true, title: 'view' } );
    visible.addEventListener( 'change', () => l.layer?.setVisible( visible.checked ) );
    l.item = make( 'li', {}, visible, make( 'span', { textContent: name } )
                 , button( '⊕', 'center (shift+click: fit)', e => center_on( l, e.shiftKey ) )
                 , button( '↑', 'move up', () => { l.item.previousElementSibling?.before( l.item ); reorder(); } )
                 , button( '↓', 'move down', () => { l.item.nextElementSibling?.after( l.item ); reorder(); } )
                 , button( '×', 'remove', () => { l.removed = true; if( l.layer ) { map.removeLayer( l.layer ); } l.item.remove(); layers.splice( layers.indexOf( l ), 1 ); } ) );
    list.prepend( l.item );
    layers.push( l );
    try
    {
        const loaded = await ( is_csv ? csv_layer : image_layer )( options );
        if( l.removed ) { return; }
        Object.assign( l, loaded );
        l.layer.setVisible( visible.checked );
        map.addLayer( l.layer );
        reorder();
        center_on( l, true );
    }
    catch( e ) { l.item.append( make( 'p', { className: 'error', textContent: `error: ${ e.message }` } ) ); }
}

function set_base( options )
{
    if( base ) { map.removeLayer( base ); }
    const result = tile_layer( ol, options );
    base = result.layer;
    base.setZIndex( 0 );
    map.addLayer( base );
    note.textContent = result.note ?? '';
}

function form( title, values, choices, caption, on_submit )
{
    const inputs = Object.keys( values ).map( key =>
    {
        const i = choices[ key ] ? make( 'select', { name: key }, ...choices[ key ].map( c => make( 'option', { value: c, textContent: c } ) ) ) : make( 'input', { name: key } );
        i.value = values[ key ];
        return i;
    } );
    const f = make( 'form', { autocomplete: 'off' }, ...inputs.map( i => make( 'label', {}, make( 'span', { textContent: i.name.replace( /_/g, ' ' ) } ), i ) ), make( 'button', { type: 'submit', textContent: caption } ) );
    f.addEventListener( 'submit', e => { e.preventDefault(); say( '' ); on_submit( Object.fromEntries( inputs.map( i => [ i.name, i.value ] ) ) ); } );
    side.append( make( 'details', {}, make( 'summary', { textContent: title } ), f ) );
}

const parse_layer = s => Object.fromEntries( s.split( ';' ).map( p => { const [ key, ...value ] = p.split( '=' ); return [ key, value.join( '=' ) ]; } ) );

async function main()
{
    document.documentElement.dataset.theme = 'dark';
    const query = parse_query( location.search );
    let config = {};
    const file = query.config ?? 'config/map.json';
    try { config = JSON.parse( await get_again( file ) ); }
    catch( e ) { if( query.config !== undefined || e instanceof SyntaxError ) { say( `error reading ${ file }: ${ e.message }` ); } } // default config is optional
    const options = { imagery_set: config.imagery_set || 'Road', bing_maps_key: config.bing_maps_key || '', tiles: config.tiles || '' };
    for( const key in options ) { if( key in query ) { options[ key ] = query[ key ] ?? ''; } }
    side.append( message, note, list );
    try { ol = await load_ol(); } catch( e ) { say( `error: ${ e.message }` ); return; }
    map = new ol.Map( { target: 'map', view: new ol.View( { center: ol.proj.fromLonLat( default_center ), minZoom: 1, maxZoom: 40, zoom: 30, zoomFactor: 1.5 } ) } );
    globalThis.cats_map = map; // for debugging and tests
    set_base( options );
    form( 'map options', options, { imagery_set: [ 'Road', 'Aerial', 'AerialWithLabels' ] }, 'apply', set_base );
    form( 'add csv layer', csv_defaults, { geometry: [ 'line', 'point' ] }, 'add', add );
    form( 'add image layer', { image: '', extent: '' }, {}, 'add', add );
    for( const l of config.layers ?? [] ) { add( l ); }
    for( const l of [].concat( query.layer ?? [] ) ) { add( parse_layer( l ) ); }
    if( 'filename' in query || 'image' in query ) { add( { ...query } ); }
}

main();
