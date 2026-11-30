// dialogs; not window.prompt() and window.confirm(), since those stop polling
function open( text, buttons, input )
{
    return new Promise( resolve =>
    {
        const dialog = document.createElement( 'dialog' );
        dialog.className = 'ask';
        const form = document.createElement( 'form' );
        form.method = 'dialog';
        const p = document.createElement( 'p' );
        p.textContent = text;
        const error = Object.assign( document.createElement( 'p' ), { className: 'error' } );
        error.setAttribute( 'role', 'alert' );
        const row = Object.assign( document.createElement( 'div' ), { className: 'buttons' } );
        let result;
        for( const caption of buttons )
        {
            const b = Object.assign( document.createElement( 'button' ), { type: caption == 'cancel' ? 'button' : 'submit', textContent: caption, value: caption } );
            if( caption == 'cancel' ) { b.addEventListener( 'click', () => dialog.close() ); }
            row.append( b );
        }
        form.append( p, ...( input ? [ input.element, error ] : [] ), row );
        form.addEventListener( 'submit', event =>
        {
            const problem = input?.check( input.element.value.trim() );
            if( problem ) { event.preventDefault(); error.textContent = problem; return; }
            result = input ? input.element.value.trim() : event.submitter?.value;
        } );
        dialog.addEventListener( 'keydown', event => event.stopPropagation() );
        dialog.addEventListener( 'close', () => { dialog.remove(); resolve( result ); } );
        dialog.append( form );
        document.body.append( dialog );
        dialog.showModal();
        input?.element.select();
    } );
}

export const choose_button = ( text, ...buttons ) => open( text, [ ...buttons, 'cancel' ] ); // undefined, if cancelled

export function ask( text, value, check, caption = 'ok' ) // check: value -> problem, if any; undefined, if cancelled
{
    const element = Object.assign( document.createElement( 'input' ), { type: 'text', value, maxLength: 50 } );
    element.setAttribute( 'aria-label', text );
    return open( text, [ caption, 'cancel' ], { element, check } );
}
