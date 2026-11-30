import { feed, set_html } from '../feed.js';

export class text_feed extends feed
{
    constructor( ...args )
    {
        super( ...args );
        if( this.config.height > 0 && !this.has_buttons ) { this.output.style.minHeight = `${ this.config.height }px`; }
    }

    show( data )
    {
        const text = ( data ?? '' ).replace( /\n$/, '' ) || '&nbsp;'; // html, not plain text: links etc are allowed
        let pre = this.has_buttons ? this.output.querySelector( 'pre' ) : null;
        if( !pre )
        {
            pre = document.createElement( 'pre' );
            if( this.has_buttons ) { pre.style.maxHeight = `${ this.config.height > 0 ? this.config.height : 100 }px`; }
            else if( this.config.style !== undefined ) { pre.setAttribute( 'style', this.config.style ); }
            this.output.append( pre );
        }
        set_html( pre, text );
        pre.scrollTop = 0;
        this.draw();
    }

    options() { return [ [ 'show items', this.config.text, 'show_items', { min: 0, step: 1 }, () => this.draw() ] ]; }

    draw() { while( this.output.children.length > this.config.text.show_items ) { this.output.firstElementChild.remove(); } }
}
