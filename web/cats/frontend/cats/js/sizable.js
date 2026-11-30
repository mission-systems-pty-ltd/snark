// element that user can resize by its corner; sizes are kept by layout
export class sizable
{
    #applied;

    constructor( element, both = false )
    {
        this.element = element;
        this.element.classList.add( 'sizable', ...( both ? [ 'both' ] : [] ) );
        this.both = both;
        this.#applied = this.#style;
    }

    get #style() { return `${ this.element.style.width } ${ this.both ? this.element.style.height : '' }`; }

    set( width, height ) // undefined: default size
    {
        this.element.style.width = width ? `${ width }px` : '';
        this.element.style.height = this.both && height ? `${ height }px` : '';
        this.#applied = this.#style;
    }

    user_size() // if changed by user since the last call
    {
        if( this.#style == this.#applied ) { return undefined; }
        this.#applied = this.#style;
        const width = parseFloat( this.element.style.width ), height = parseFloat( this.element.style.height );
        return { ...( width ? { width } : {} ), ...( this.both && height ? { height } : {} ) };
    }
}
