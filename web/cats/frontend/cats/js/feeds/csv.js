// csv, csv-table
import { feed, set_html } from '../feed.js';

const make = ( tag, text = '' ) => { const e = document.createElement( tag ); e.textContent = text; return e; };
const is_number = s => /^[+-]?\d+(\.\d+)?$/.test( s );

function limits( list ) // csv list of numbers, possibly empty -> { column: value }
{
    const result = {};
    String( list ?? '' ).split( ',' ).forEach( ( v, i ) => { if( v && !isNaN( v ) ) { result[i] = Number( v ); } } );
    return result;
}

export class csv_feed extends feed
{
    constructor( ...args )
    {
        super( ...args );
        this.table = document.createElement( 'table' );
        this.head_row = this.table.createTHead();
        this.output.append( this.table );
        this.init_fields();
        this.init_ranges();
    }

    get is_table() { return this.config.type == 'csv-table'; }

    init_fields()
    {
        this.head_row.replaceChildren();
        const fields = this.config.csv.fields;
        if( !fields ) { return; }
        const row = this.head_row.insertRow();
        for( const f of this.is_table ? String( fields ).split( ',' ) : [ fields ] ) { row.append( make( 'th', f ) ); }
    }

    init_ranges() { this.min = limits( this.config.csv.min ); this.max = limits( this.config.csv.max ); }

    #color( value, column )
    {
        if( !value || isNaN( value ) ) { return; }
        if( column in this.min && Number( value ) < this.min[ column ] ) { return this.config.csv.min_color; }
        if( column in this.max && Number( value ) > this.max[ column ] ) { return this.config.csv.max_color; }
    }

    show( data )
    {
        const { csv } = this.config;
        const rows = data ? data.split( '\n' ).map( line => line.split( ',' ) ) : null;
        const colors = rows?.map( r => r.map( ( v, i ) => this.#color( v, i ) ) );
        if( rows ) { this.alert( csv.threshold_alert && colors.some( r => r.some( c => c !== undefined ) ) ); }
        const body = document.createElement( 'tbody' );
        if( rows && this.is_table ) { this.#fill( body, rows, colors ); }
        else
        {
            const text = rows ? rows.map( ( r, i ) => r.map( ( v, j ) => colors[i][j] ? `<span style="color:${ colors[i][j] }">${ v }</span>` : v ).join( ',' ) ).join( '\n' ).replace( /\n$/, '' ) : '&nbsp;';
            const cell = body.insertRow().insertCell();
            if( this.is_table ) { cell.colSpan = Math.max( 1, this.head_row.querySelectorAll( 'th' ).length ); }
            const target = csv.html ? cell : cell.appendChild( make( 'pre' ) );
            set_html( target, text ); // html, not plain text, same as in text feed
        }
        this.table.append( body );
        this.draw();
    }

    #fill( body, rows, colors )
    {
        const spaces = [], numbers = [];
        for( const r of rows ) { r.forEach( ( v, j ) => { spaces[j] ||= v.includes( ' ' ); numbers[j] ||= is_number( v ); } ); }
        rows.forEach( ( r, i ) =>
        {
            if( r.length == 1 && !r[0] ) { return; }
            const row = body.insertRow();
            r.forEach( ( v, j ) =>
            {
                const cell = row.insertCell();
                if( !spaces[j] && numbers[j] ) { cell.className = 'number'; }
                const value = numbers[j] && this.context.is_mobile && !isNaN( parseFloat( v ) ) ? parseFloat( v ).toFixed( 3 ) : v;
                if( this.config.csv.html && !colors[i][j] ) { set_html( cell, value ); return; }
                const pre = cell.appendChild( make( 'pre', value ) );
                if( colors[i][j] ) { pre.style.color = colors[i][j]; }
            } );
        } );
    }

    draw() { while( this.table.tBodies.length > this.config.csv.show_items ) { this.table.tBodies[0].remove(); } }

    options()
    {
        const { csv } = this.config;
        return [
            [ 'show items', csv, 'show_items', { min: 0, step: 1 }, () => this.draw() ],
            [ 'fields', csv, 'fields', 'text', () => this.init_fields() ],
            [ 'min', csv, 'min', 'text', () => this.init_ranges() ],
            [ 'max', csv, 'max', 'text', () => this.init_ranges() ],
            [ 'threshold alert', csv, 'threshold_alert', 'checkbox' ]
        ];
    }
}
