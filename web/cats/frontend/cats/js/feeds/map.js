// points on a map or on an image
import { feed } from '../feed.js';
import { sizable } from '../sizable.js';
import { is_literal, literal, load_extent } from '../extent.js';
import { default_center, load_ol, tile_layer } from '../ol.js';
import { load_image } from './image.js';
import { point_settings } from './track.js';

export class map_feed extends feed
{
    #timer = null;
    #base = 0; // which change of base layer is the latest
    #first = true;

    constructor( ...args )
    {
        super( ...args );
        this.frame = document.createElement( 'div' );
        this.frame.className = 'map';
        this.note = document.createElement( 'div' );
        this.note.className = 'hint';
        this.output.append( this.frame );
        this.body.append( this.note );
        this.sizable = new sizable( this.frame, true );
        this.ready = this.#init().catch( e => this.say_problem( `error: ${ e.message }` ) );
    }

    async #init()
    {
        const ol = this.ol = await load_ol();
        if( this.closed ) { return; }
        this.features = new ol.source.Vector();
        this.map = new ol.Map( { target: this.frame, layers: [ new ol.layer.Vector( { source: this.features } ) ] } );
        this.observer = new ResizeObserver( () => this.map.updateSize() );
        this.observer.observe( this.frame );
        this.reset_draw_interval();
        await this.set_base();
    }

    reset_draw_interval()
    {
        clearInterval( this.#timer );
        this.#timer = setInterval( () => this.draw(), this.config.map.draw_interval );
    }

    close()
    {
        this.closed = true;
        clearInterval( this.#timer );
        this.observer?.disconnect();
        this.map?.setTarget( null );
        super.close();
    }

    async set_base()
    {
        const id = ++this.#base;
        const { ol, config: { map: c } } = this;
        if( !ol ) { return; }
        try
        {
            this.note.textContent = '';
            this.say_problem( '' );
            if( !c.image || this.force_tiles ) { const { layer, note } = tile_layer( ol, c ); this.note.textContent = note ?? ''; this.#set_layer( layer, null ); return; }
            let extent, degrees = false;
            if( c.extent && is_literal( c.extent ) ) { extent = literal( c.extent ); }
            else
            {
                const image = await load_image( c.image );
                degrees = !!c.extent;
                extent = c.extent ? ol.proj.transformExtent( await load_extent( c.extent, image.naturalWidth, image.naturalHeight ), 'EPSG:4326', 'EPSG:3857' ) : [ 0, 0, image.naturalWidth, image.naturalHeight ];
                if( id != this.#base || this.closed ) { return; }
            }
            const projection = degrees ? ol.proj.get( 'EPSG:3857' ) : new ol.proj.Projection( { code: `pixels-${ this.path }-${ id }`, units: 'pixels', extent } );
            this.#set_layer( new ol.layer.Image( { source: new ol.source.ImageStatic( { url: c.image, projection, imageExtent: extent } ) } ), { projection, extent, degrees } );
        }
        catch( e ) { if( id == this.#base ) { this.say_problem( `error: ${ e.message }` ); } }
    }

    #set_layer( layer, image )
    {
        const { ol, map } = this;
        const was_tiles = this.is_tiles;
        const old = map.getView();
        if( this.base_layer ) { map.removeLayer( this.base_layer ); }
        this.base_layer = layer;
        this.is_tiles = !image;
        if( ( this.degrees ?? null ) !== ( !image || image.degrees ) ) { this.features.clear(); this.#first = true; } // coordinates mean something else now
        this.degrees = !image || image.degrees;
        map.getLayers().insertAt( 0, layer );
        if( image )
        {
            map.setView( new ol.View( { projection: image.projection, center: ol.extent.getCenter( image.extent ), minZoom: 1, maxZoom: 40, zoomFactor: 1.5, zoom: 1, showFullExtent: true } ) );
            map.getView().fit( image.extent, { size: map.getSize() ?? [ 500, 500 ] } );
        }
        else if( !was_tiles ) { map.setView( new ol.View( { center: ol.proj.fromLonLat( default_center ), minZoom: 1, maxZoom: 30, zoom: 17 } ) ); }
        else { map.setView( old ); }
    }

    show( data )
    {
        if( !this.features || !this.base_layer ) { return; }
        if( !data ) { if( this.lost ) { this.features.clear(); } return; }
        const { ol } = this;
        const point = data.split( ',' ).map( Number ).slice( 0, 2 );
        if( point.length < 2 || point.some( isNaN ) ) { throw new Error( `expected longitude,latitude or x,y; got: ${ data.trim() }` ); }
        const at = this.degrees ? ol.proj.fromLonLat( point ) : point;
        const feature = new ol.Feature( new ol.geom.Point( at ) );
        feature.alpha = 1;
        feature.setStyle( f => this.#style( f.alpha ) );
        if( !this.config.map.trail ) { this.features.clear(); }
        this.features.addFeature( feature );
        const view = this.map.getView();
        if( this.#first ) { this.#first = false; view.setCenter( at ); }
        else if( this.config.map.follow ) { if( this.config.refresh.interval > 0.1 ) { view.animate( { center: at, duration: 100 } ); } else { view.setCenter( at ); } }
    }

    #style( alpha )
    {
        const { ol, config: { map: c } } = this;
        const faded = color => { try { const a = [ ...ol.color.asArray( color ) ]; a[3] *= alpha; return a; } catch { return color; } };
        return new ol.style.Style( { image: new ol.style.Circle( {
            radius: Math.max( 0, c.radius ),
            fill: new ol.style.Fill( { color: faded( c.fill ) } ),
            stroke: c.stroke_width ? new ol.style.Stroke( { color: faded( c.stroke ), width: c.stroke_width } ) : undefined } ) } );
    }

    draw()
    {
        const { alpha_step } = this.config.map;
        if( !( alpha_step > 0 ) || !this.features ) { return; }
        for( const f of this.features.getFeatures() ) { f.alpha -= alpha_step; if( f.alpha > 0 ) { f.changed(); } else { this.features.removeFeature( f ); } }
    }

    set_size( width, height ) { this.sizable.set( width, height ); }
    user_size() { return this.sizable.user_size(); }

    options()
    {
        const { map } = this.config;
        const base = () => { this.force_tiles = false; this.set_base(); };
        const tiles = () => { this.force_tiles = true; this.set_base(); };
        const restyle = row => [ ...row, () => this.features?.changed() ];
        return [
            [ 'imagery set', map, 'imagery_set', [ '', 'Aerial', 'AerialWithLabels', 'Road' ], v => v ? tiles() : base() ],
            [ 'bing maps key', map, 'bing_maps_key', 'text', tiles ],
            [ 'tiles', map, 'tiles', 'text', tiles ],
            [ 'image', map, 'image', 'text', base ],
            [ 'extent', map, 'extent', 'text', base ],
            [ 'follow', map, 'follow', 'checkbox' ],
            [ 'trail', map, 'trail', 'checkbox' ],
            [ 'draw interval (ms)', map, 'draw_interval', { min: 1, step: 1 }, () => this.reset_draw_interval() ],
            ...point_settings( map ).map( restyle )
        ];
    }
}
