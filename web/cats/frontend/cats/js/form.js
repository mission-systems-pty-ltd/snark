// feed forms: fields, buttons, serialisation
import { encode } from './request.js';

const path_of = ( key, prefix ) => prefix.length == 0 ? key : isNaN( key ) ? `${ prefix }/${ key }` : `${ prefix }[${ key }]`;

// nested values -> flat { path: value }; arrays are flattened, too, unless listed in dropdowns
export function flatten( values, dropdowns = [], prefix = '', result = Object.create( null ) )
{
    for( const key in values )
    {
        const path = path_of( key, prefix );
        if( typeof values[ key ] == 'object' && !dropdowns.includes( path ) ) { flatten( values[ key ], dropdowns, path, result ); }
        else { result[ path ] = values[ key ]; }
    }
    return result;
}

// form config -> { fields, show, names }; names: explicit list of buttons, empty: default buttons
export function parse( form )
{
    const fields = flatten( form?.fields, form?.dropdowns ?? [] );
    const list = value => Array.isArray( value ) && value.length > 0 ? value : undefined;
    const names = list( form?.buttons?.names ) ?? list( form?.buttons?.show );
    const show = names !== undefined || form?.buttons?.show === true || form?.buttons?.show === 'true';
    return { fields, show, names: names ?? [] };
}

export class feed_form
{
    constructor( fields, on_input = () => this.enable() )
    {
        this.element = document.createElement( 'form' );
        this.element.autocomplete = 'off';
        this.element.addEventListener( 'submit', event => event.preventDefault() ); // enter key still clicks the first submit button
        this.element.addEventListener( 'input', event => { this.#unmark( [ event.target ] ); on_input(); this.on_edit( [ event.target ] ); } );
        for( const name in fields ) { this.#add( name, fields[ name ] ); }
        this.buttons = document.createElement( 'div' );
        this.buttons.className = 'buttons';
        this.message = document.createElement( 'div' );
        this.message.className = 'message';
        this.message.setAttribute( 'role', 'status' );
        this.element.append( this.buttons, this.message );
    }

    on_edit( fields ) {} // to override: fields changed by user

    get named() { return [ ...this.element.elements ].filter( e => e.name && e.tagName != 'BUTTON' ); }

    mark_remembered( fields ) // stale values must not look like those from frontend.json
    {
        fields.forEach( e => e.classList.add( 'remembered' ) );
        if( fields.length == 0 ) { return; }
        this.note = document.createElement( 'div' );
        this.note.className = 'note';
        this.note.textContent = 'marked values: remembered from before';
        this.buttons.before( this.note );
    }

    #unmark( fields )
    {
        fields.forEach( e => e.classList.remove( 'remembered' ) );
        if( this.note && !this.element.querySelector( '.remembered' ) ) { this.note.remove(); this.note = undefined; }
    }

    #add( name, value )
    {
        const label = document.createElement( 'label' );
        const caption = document.createElement( 'span' );
        caption.textContent = name;
        let input;
        if( Array.isArray( value ) )
        {
            input = document.createElement( 'select' );
            for( const v of value ) { const o = document.createElement( 'option' ); o.textContent = v; input.append( o ); }
        }
        else
        {
            input = document.createElement( 'input' );
            input.type = typeof value == 'number' ? 'number' : typeof value == 'boolean' ? 'checkbox' : 'text';
            if( input.type == 'checkbox' ) { input.value = 'true'; input.defaultChecked = value; }
            else { input.defaultValue = value; }
            if( input.type == 'number' ) { input.step = 'any'; }
        }
        input.name = name;
        label.append( caption, input );
        this.element.append( label );
    }

    get inputs() { return [ ...this.element.querySelectorAll( 'input' ) ]; }

    add_button( caption, value, on_click, kind = 'primary' )
    {
        const button = document.createElement( 'button' );
        button.type = kind == 'plain' ? 'button' : 'submit';
        button.className = kind;
        button.textContent = caption.toLowerCase();
        button.value = value;
        button.addEventListener( 'click', event => { event.preventDefault(); on_click( button ); } );
        this.buttons.append( button );
        return button;
    }

    serialize()
    {
        return [ ...this.element.elements ]
            .filter( e => e.name && !e.disabled && ( e.tagName == 'SELECT' ? e.selectedIndex >= 0 : e.tagName == 'INPUT' && ( e.type != 'checkbox' || e.checked ) ) )
            .map( e => `${ encode( e.name ) }=${ encode( e.value ) }` ).join( '&' );
    }

    clear() // number inputs are left alone: historical behaviour
    {
        for( const e of this.element.elements )
        {
            if( e.type == 'text' ) { e.value = ''; }
            else if( e.type == 'checkbox' ) { e.checked = false; }
            else if( e.tagName == 'SELECT' ) { e.selectedIndex = e.length > 0 ? 0 : -1; }
            else if( e.tagName == 'BUTTON' ) { e.disabled = true; }
        }
        const cleared = this.named.filter( e => e.type != 'number' );
        this.#unmark( cleared );
        this.on_edit( cleared );
    }

    enable() { for( const b of this.buttons.children ) { b.disabled = false; } }

    fill( text ) // lines of <field>=<value>
    {
        for( const line of text.split( '\n' ) )
        {
            const key = line.split( '=' )[0];
            if( key.trim().length == 0 ) { continue; }
            for( const i of this.inputs ) { if( i.name == key ) { i.value = line.slice( key.length + 1 ); this.#unmark( [ i ] ); } }
        }
    }

    set_readonly( on )
    {
        for( const i of this.inputs ) { i.readOnly = on; if( on ) { i.title = 'readonly'; } else { i.removeAttribute( 'title' ); } }
    }

    say( text, is_error = false )
    {
        this.message.textContent = text;
        this.message.classList.toggle( 'error', is_error );
    }
}
