// grid with axes drawn over image, stream, track
export class grid
{
    constructor( container, options )
    {
        this.options = options;
        this.canvas = document.createElement( 'canvas' );
        this.canvas.className = 'grid';
        container.append( this.canvas );
    }

    resize( width, height )
    {
        if( this.canvas.width != width || this.canvas.height != height ) { Object.assign( this.canvas, { width, height } ); }
        this.draw();
    }

    draw()
    {
        const { canvas, options: o } = this;
        const c = canvas.getContext( '2d' );
        const { width, height } = canvas;
        canvas.hidden = !o.show;
        c.clearRect( 0, 0, width, height );
        const x_range = o.x.min < o.x.max ? o.x.max - o.x.min : NaN;
        const y_range = o.y.min < o.y.max ? o.y.max - o.y.min : NaN;
        const x0 = width * ( 0 - o.x.min ) / x_range + o.x_offset;
        const y0 = height * ( 1 + o.y.min / y_range ) + o.y_offset;
        const line = ( color, w, x1, y1, x2, y2 ) => { c.strokeStyle = color; c.lineWidth = w; c.beginPath(); c.moveTo( x1, y1 ); c.lineTo( x2, y2 ); c.stroke(); };
        const text = ( s, x, y ) => { if( o.labels.show ) { c.font = o.labels.font; c.fillStyle = o.labels.color; c.fillText( s, x, y ); } };
        const steps = ( axis, range, length, zero, sign ) => // [ value, pixel ]
        {
            const result = [], pixels = length * axis.step / range;
            if( !( axis.step > 0 && pixels > 0.5 ) ) { return result; } // otherwise too dense to see anything, and may take forever
            for( let i = 1; +( zero + i * pixels ).toFixed( 10 ) <= length; ++i ) { result.push( [ sign * i * axis.step, zero + i * pixels ] ); }
            for( let i = 1; +( zero - i * pixels ).toFixed( 10 ) >= 0; ++i ) { result.push( [ -sign * i * axis.step, zero - i * pixels ] ); }
            return result;
        };
        const label = v => +v.toFixed( 10 );
        const l = o.step_length;
        if( !isNaN( y0 ) )
        {
            for( const [ value, x ] of isNaN( x0 ) ? [] : steps( o.x, x_range, width, x0, 1 ) )
            {
                if( o.grid_lines.show ) { line( o.grid_lines.color, o.grid_lines.width, x, 0, x, height ); }
                line( o.x.color, o.axis_width, x, y0 - l, x, y0 + l );
                text( label( value ), x + 2, y0 - 5 );
            }
            line( o.x.color, o.axis_width, 0, y0, width, y0 );
        }
        if( !isNaN( x0 ) )
        {
            for( const [ value, y ] of isNaN( y0 ) ? [] : steps( o.y, y_range, height, y0, -1 ) )
            {
                if( o.grid_lines.show ) { line( o.grid_lines.color, o.grid_lines.width, 0, y, width, y ); }
                line( o.y.color, o.axis_width, x0 - l, y, x0 + l, y );
                text( label( value ), x0 + 5, y - 5 );
            }
            line( o.y.color, o.axis_width, x0, 0, x0, height );
        }
        if( !isNaN( x0 ) && !isNaN( y0 ) && ( o.x.step || o.y.step ) ) { text( 0, x0 + 5, y0 - 5 ); }
    }

    static settings( o, draw )
    {
        const size = { min: 0.1, step: 'any' };
        const axis = ( name, a ) => [ [ `${ name } min`, a, 'min', {}, draw ], [ `${ name } max`, a, 'max', {}, draw ], [ `${ name } step`, a, 'step', { min: 0, step: 'any' }, draw ], [ `${ name } color`, a, 'color', 'text', draw ] ];
        return [
            [ 'grid: show', o, 'show', 'checkbox', draw ],
            [ 'grid: axis width', o, 'axis_width', size, draw ],
            [ 'grid: step length', o, 'step_length', size, draw ],
            [ 'grid: x offset (pixels)', o, 'x_offset', {}, draw ],
            [ 'grid: y offset (pixels)', o, 'y_offset', {}, draw ],
            ...axis( 'grid: x', o.x ),
            ...axis( 'grid: y', o.y ),
            [ 'grid: lines', o.grid_lines, 'show', 'checkbox', draw ],
            [ 'grid: line color', o.grid_lines, 'color', 'text', draw ],
            [ 'grid: line width', o.grid_lines, 'width', size, draw ],
            [ 'grid: labels', o.labels, 'show', 'checkbox', draw ],
            [ 'grid: label color', o.labels, 'color', 'text', draw ],
            [ 'grid: label font', o.labels, 'font', 'text', draw ]
        ];
    }
}
