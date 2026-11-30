// graph: bars, latest on the right
import { feed, set_html } from '../feed.js';

const size = { bars: 60, height: 222 }; // same as in the old frontend
const make = ( class_name, tag = 'div' ) => { const e = document.createElement( tag ); e.className = class_name; return e; };

export class graph_feed extends feed
{
    constructor( ...args )
    {
        super( ...args );
        const { how, max } = this.config.graph;
        if( how !== undefined && how != 'interlaced' ) { throw new Error( [ 'stacked', 'overlayed' ].includes( how ) ? `graph/how: ${ how }: todo` : `graph/how: expected "interlaced", "stacked", or "overlayed"; got: "${ how }"` ); }
        this.default_threshold = { value: max, color: '#5cb85c' };
        this.exceeded = { value: Number.MAX_VALUE, color: '#d9534f', alert: true };
        this.text = make( 'graph-text' );
        this.text.textContent = ' ';
        this.labels = make( 'graph-labels' );
        this.bars = make( 'graph-bars' );
        const plot = make( 'graph-plot' );
        plot.append( this.labels, this.bars );
        this.output.classList.add( 'graph' );
        this.output.append( this.text, plot );
        this.draw();
    }

    draw() // min or max changed: start again
    {
        const { min, max, units, thresholds } = this.config.graph;
        const label = value =>
        {
            const e = make( 'graph-label', 'span' );
            e.textContent = `${ value }${ units ?? '' }`;
            e.style.top = `${ this.#y( value ) - 9 }px`;
            return e;
        };
        const shown = thresholds.map( t => t.value ).filter( v => v >= min && v <= max );
        this.labels.replaceChildren( ...shown.map( label ), ...( shown.includes( max ) ? [] : [ label( max ) ] ), label( min ) );
        this.bars.replaceChildren( ...Array.from( { length: size.bars }, () =>
        {
            const column = make( 'graph-column' );
            column.append( make( 'graph-bar' ) );
            for( const t of thresholds.filter( t => t.value <= max ) )
            {
                const line = make( 'graph-threshold' );
                line.style.top = `${ this.#y( t.value ) }px`;
                line.style.background = t.color;
                column.append( line );
            }
            return column;
        } ) );
    }

    #y( value ) // pixels from the top
    {
        const { min, max } = this.config.graph;
        return size.height * ( 1 - Math.min( 1, Math.max( 0, ( value - min ) / ( max - min ) ) ) );
    }

    #range( value ) // [ top, bottom ] of bar in pixels
    {
        const { min, max } = this.config.graph;
        if( max > 0 && min < 0 ) { return [ this.#y( Math.max( value, 0 ) ), this.#y( Math.min( value, 0 ) ) ]; }
        return [ this.#y( max <= 0 ? max : value ), this.#y( min >= 0 ? min : value ) ];
    }

    #threshold( value )
    {
        const { thresholds } = this.config.graph;
        return thresholds.length == 0 ? this.default_threshold : thresholds.find( t => value <= t.value ) ?? this.exceeded;
    }

    show( data )
    {
        const { min, max, units, series } = this.config.graph;
        const values = data ? data.split( ',' ) : [];
        const text = values.map( v => v + ( units || '' ) ).join( ' ' ) || 'n/a';
        set_html( this.text, text );
        const otherwise = min < 0 && max > 0 ? 0 : max <= 0 ? max : min;
        let alert = false;
        values.forEach( ( v, i ) =>
        {
            const value = isNaN( v ) ? otherwise : Number( v );
            const threshold = this.#threshold( value );
            const [ top, bottom ] = this.#range( value );
            const column = this.bars.firstElementChild;
            this.bars.append( column );
            column.title = `${ text } @ ${ new Date( this.updated ) }`;
            const bar = column.firstElementChild;
            bar.style.top = `${ top }px`;
            bar.style.height = `${ bottom - top }px`;
            bar.style.background = ( isNaN( v ) ? undefined : series?.[i]?.color ) ?? threshold.color;
            for( const line of [ ...column.children ].slice( 1 ) ) { const y = parseFloat( line.style.top ); line.hidden = y >= top && y < bottom; }
            alert ||= !!threshold.alert;
        } );
        if( this.config.alert && values.length > 0 ) { this.alert( alert ); } // any of values
    }

    options()
    {
        const { graph } = this.config;
        return [ [ 'max', graph, 'max', {}, () => this.draw() ], [ 'min', graph, 'min', {}, () => this.draw() ] ];
    }
}
