// openlayers, loaded only if there are maps: 1 MB
let loading = null;

export function load_ol()
{
    loading ??= new Promise( ( resolve, reject ) =>
    {
        const base = new URL( '../lib/ol/', import.meta.url );
        document.head.append( Object.assign( document.createElement( 'link' ), { rel: 'stylesheet', href: new URL( 'ol.css', base ) } ) );
        const script = Object.assign( document.createElement( 'script' ), { src: new URL( 'ol.js', base ) } );
        script.onload = () => resolve( globalThis.ol );
        script.onerror = () => { loading = null; reject( new Error( 'failed to load OpenLayers' ) ); };
        document.head.append( script );
    } );
    return loading;
}

// { layer, note }; tiles: optional url template, e.g. tiles/{z}/{x}/{y}.png
export function tile_layer( ol, { tiles, bing_maps_key, imagery_set } )
{
    if( tiles ) { return { layer: new ol.layer.Tile( { source: new ol.source.XYZ( { url: tiles } ) } ) }; }
    if( bing_maps_key ) { return { layer: new ol.layer.Tile( { source: new ol.source.BingMaps( { imagerySet: imagery_set || 'Aerial', key: bing_maps_key } ) } ) }; }
    return { layer: new ol.layer.Tile( { source: new ol.source.OSM() } ), note: /^Aerial/.test( imagery_set ?? '' ) ? `${ imagery_set }: no aerial imagery without bing maps key or tiles url; showing OpenStreetMap` : '' };
}

export const default_center = [ 151.193698, -33.890146 ]; // longitude, latitude
