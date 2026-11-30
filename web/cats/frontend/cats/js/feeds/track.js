// points drawn over an image
import { feed } from '../feed.js';
import { grid } from '../grid.js';
import { sizable } from '../sizable.js';
import { is_literal, literal, load_extent } from '../extent.js';
import { load_image } from './image.js';

const min_height = 269;

export const point_settings = o => [
    [ 'alpha step', o, 'alpha_step', { min: 0, max: 1, step: 'any' } ],
    [ 'radius', o, 'radius', { min: 0, step: 'any' } ],
    [ 'fill', o, 'fill', 'text' ],
    [ 'stroke', o, 'stroke', 'text' ],
    [ 'stroke width', o, 'stroke_width', { min: 0, step: 'any' } ]
];

export class track_feed extends feed
{
    #timer = null;

    constructor( ...args )
    {
        super( ...args );
        this.points = [];
        this.frame = document.createElement( 'div' );
        this.frame.className = 'frame track';
        this.canvas = document.createElement( 'canvas' );
        this.frame.append( this.canvas );
        this.output.append( this.frame );
        this.canvas_context = this.canvas.getContext( '2d' );
        this.grid = new grid( this.frame, this.config.grid );
        this.grid.canvas.hidden = true;
        this.sizable = new sizable( this.frame );
        this.set_image();
        this.reset_draw_interval();
    }

    reset_draw_interval()
    {
        clearInterval( this.#timer );
        this.#timer = setInterval( () => this.draw(), this.config.track.draw_interval );
    }

    close() { clearInterval( this.#timer ); super.close(); }

    async set_image()
    {
        const { image } = this.config.track;
        this.frame.style.backgroundImage = '';
        this.extent = undefined;
        this.say_problem( '' );
        if( !image ) { this.ready = true; return; }
        this.ready = false;
        try
        {
            this.image = await load_image( image );
            if( image !== this.config.track.image ) { return; }
            this.frame.style.backgroundImage = `url("${ this.image.src }")`;
            this.canvas.width = this.image.naturalWidth;
            this.canvas.height = this.image.naturalHeight;
            this.apply_scale();
            this.grid.resize( this.canvas.width, this.canvas.height );
            await this.set_extent();
        }
        catch( e ) { this.say_problem( `error: ${ image }: ${ e.message }` ); }
    }

    async set_extent()
    {
        const { extent } = this.config.track;
        this.extent = undefined;
        this.ready = false;
        this.say_problem( '' );
        try
        {
            if( extent ) { this.extent = is_literal( extent ) ? literal( extent ) : await load_extent( extent, this.canvas.width, this.canvas.height ); }
            this.ready = true; // until then points would be drawn at wrong places
            if( this.waiting ) { const data = this.waiting; this.waiting = undefined; this.show( data ); }
        }
        catch( e ) { this.say_problem( `error: ${ e.message }` ); }
    }

    apply_scale()
    {
        if( !this.image ) { return; }
        const scale = Math.max( this.config.track.scale, 100 * min_height / this.canvas.height ) / 100;
        this.sizable.set( this.canvas.width * scale );
    }

    set_size( width )
    {
        this.initial_scale ??= this.config.track.scale;
        if( width ) { this.fixed_width = width; this.sizable.set( width ); }
        else if( this.fixed_width ) { this.fixed_width = undefined; this.config.track.scale = this.initial_scale; this.apply_scale(); }
    }

    user_size()
    {
        const size = this.sizable.user_size();
        if( size?.width && this.image ) { this.fixed_width = size.width; this.config.track.scale = 100 * size.width / this.canvas.width; this.context.on_change( this ); }
        return size;
    }

    show( data )
    {
        if( !data ) { if( this.lost ) { this.points = []; this.waiting = undefined; } return; }
        if( !this.ready ) { this.waiting = data; return; } // image or extent not loaded yet
        let [ x, y ] = data.split( ',' ).map( Number );
        if( this.extent )
        {
            const [ x0, y0, x1, y1 ] = this.extent;
            x = this.canvas.width * ( x - x0 ) / ( x1 - x0 );
            y = this.canvas.height * ( 1 - ( y - y0 ) / ( y1 - y0 ) );
        }
        if( !this.config.track.trail ) { this.points = []; }
        this.points.push( { x, y, alpha: 1 } );
    }

    draw()
    {
        const c = this.canvas_context, t = this.config.track;
        c.clearRect( 0, 0, this.canvas.width, this.canvas.height );
        this.points = this.points.filter( p =>
        {
            c.globalAlpha = p.alpha;
            c.beginPath();
            c.arc( p.x, p.y, Math.max( 0, t.radius ), 0, 2 * Math.PI );
            c.fillStyle = t.fill;
            c.fill();
            if( t.stroke_width ) { c.lineWidth = t.stroke_width; c.strokeStyle = t.stroke; c.stroke(); }
            p.alpha -= t.alpha_step;
            return p.alpha > 0;
        } );
    }

    options()
    {
        const { track } = this.config;
        return [
            [ 'image', track, 'image', 'text', () => this.set_image() ],
            [ 'extent', track, 'extent', 'text', () => this.set_extent() ],
            [ 'scale (%)', track, 'scale', { min: 1, step: 'any' }, () => { this.fixed_width = undefined; this.apply_scale(); this.user_size(); } ],
            [ 'trail', track, 'trail', 'checkbox', on => { if( !on ) { this.points = this.points.slice( -1 ); } } ],
            [ 'draw interval (ms)', track, 'draw_interval', { min: 1, step: 1 }, () => this.reset_draw_interval() ],
            ...point_settings( track ),
            ...grid.settings( this.config.grid, () => { if( this.image ) { this.grid.draw(); } } )
        ];
    }
}
