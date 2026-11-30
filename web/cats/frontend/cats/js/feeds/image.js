import { feed } from '../feed.js';
import { request_error } from '../request.js';
import { grid } from '../grid.js';
import { sizable } from '../sizable.js';

// rather than xhr: images may come from servers that do not allow cross-origin requests; hence, http status is not known
export function load_image( url, timeout = 0 )
{
    return new Promise( ( resolve, reject ) =>
    {
        const image = new Image();
        const timer = timeout > 0 ? setTimeout( () => { image.src = ''; reject( new request_error( 'timed out', false ) ); }, timeout ) : 0;
        image.onload = () => { clearTimeout( timer ); resolve( image ); };
        image.onerror = () => { clearTimeout( timer ); reject( new request_error( 'image not loaded', false ) ); };
        image.onabort = image.onerror;
        image.src = url;
    } );
}

let dialog = null;
export function enlarge( src ) // phone: tap to see image on full screen
{
    if( !dialog )
    {
        dialog = document.createElement( 'dialog' );
        dialog.className = 'enlarged';
        dialog.append( new Image() );
        dialog.addEventListener( 'click', () => dialog.close() );
        document.body.append( dialog );
    }
    dialog.firstChild.src = src;
    dialog.showModal();
}

export class image_feed extends feed
{
    constructor( ...args )
    {
        super( ...args );
        this.frame = document.createElement( 'div' );
        this.frame.className = 'frame';
        this.output.append( this.frame );
        this.output.classList.toggle( 'unlimited', !!this.config.ignore_size_limits );
        this.grid = new grid( this.frame, this.config.grid );
        this.sizable = new sizable( this.frame );
        if( this.context.is_mobile ) { this.frame.addEventListener( 'click', () => { if( this.image ) { enlarge( this.image.src ); } } ); }
    }

    request( url, timeout = 0 ) { return load_image( url, timeout ); }

    show( image )
    {
        this.image?.remove();
        this.image = image;
        if( !image ) { this.grid.canvas.hidden = true; return; }
        image.alt = this.path;
        image.draggable = false;
        this.frame.prepend( image );
        this.grid.resize( image.naturalWidth, image.naturalHeight );
    }

    set_size( width, height ) { this.sizable.set( width, height ); }
    user_size() { return this.sizable.user_size(); }
    options() { return grid.settings( this.config.grid, () => { if( this.image ) { this.grid.draw(); } } ); }
}
