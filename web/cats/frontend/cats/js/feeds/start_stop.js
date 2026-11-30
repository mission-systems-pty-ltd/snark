// start_stop: buttons start, stop, clear; backend replies with json, see web/feeds/frontend/js/model/StartStopFeed.js
import { feed } from '../feed.js';
import { encode, append, get } from '../request.js';
import { feed_form, parse } from '../form.js';

export class start_stop_feed extends feed
{
    init_form()
    {
        const { form } = this.config;
        const parsed = parse( form );
        const names = parsed.names.length > 0 ? parsed.names : form?.fields === undefined ? [ 'start', 'stop' ] : [ 'start', 'stop', 'clear' ];
        this.has_buttons = form?.buttons === undefined || parsed.show;
        this.fields = parsed.fields;
        this.form = new feed_form( this.fields, () => this.#enable( { start: true, clear: true } ) );
        this.buttons = {};
        for( const name of [ 'start', 'stop' ] ) { if( names.includes( name ) ) { this.buttons[ name ] = this.form.add_button( name, name, b => this.submit( b, name ), name == 'stop' ? 'primary danger' : 'primary' ); } }
        if( names.includes( 'clear' ) ) { this.buttons.clear = this.form.add_button( 'clear', 'clear', () => { const { disabled } = this.buttons.stop ?? {}; this.form.clear(); if( this.buttons.stop ) { this.buttons.stop.disabled = disabled; } }, 'plain' ); } // stop stays enabled
        this.result = document.createElement( 'pre' );
        this.result.className = 'result';
        this.result.hidden = true;
        this.body.append( this.form.element );
        this.body.style.width = Object.keys( this.fields ).length > 0 ? `${ this.config.width ?? 400 }px` : '';
        this.output.append( this.result );
        this.update_readonly();
    }

    #enable( states ) { for( const name in states ) { if( this.buttons[ name ] ) { this.buttons[ name ].disabled = !states[ name ]; } } }

    async submit( button, name )
    {
        if( button.dataset.pending ) { return; }
        button.dataset.pending = true;
        try
        {
            const command = `command=${ encode( name ) }`;
            this.form.say( 'waiting for reply...' );
            const data = await get( `${ append( this.config.url, `_=${ Date.now() }` ) }&${ command }&${ this.form.serialize() }&${ command }` ); // yes, command twice: historical behaviour
            this.form.say( '' );
            const reply = JSON.parse( data );
            this.#show_reply( reply );
            this.updated = Date.now();
            this.set_lost( false );
            this.show_time();
            if( reply?.status?.code != 0 ) { return; }
            this.#enable( name == 'stop' ? { stop: false, start: true, clear: true } : { start: false, stop: true, clear: false } );
        }
        catch( e )
        {
            this.form.say( e instanceof SyntaxError ? `error: reply is not json: ${ e.message }` : e.replied ? `error: ${ e.message }` : `error: ${ e.message }; no reply, command may have run`, true );
            this.element.classList.add( 'failed' );
        }
        finally { delete button.dataset.pending; }
    }

    #show_reply( { status, output } )
    {
        this.element.classList.remove( 'failed' );
        this.error.hidden = true;
        this.form.say( '' );
        this.result.hidden = output === undefined;
        this.result.textContent = output ?? '';
        this.result.scrollTop = this.result.scrollHeight;
        if( status?.code === undefined ) { return; }
        const failed = status.code != 0;
        this.form.say( status.message || ( failed ? 'error' : 'success' ), failed );
        this.element.classList.toggle( 'failed', failed );
    }

    show( data )
    {
        if( !data ) { return; }
        const reply = JSON.parse( data );
        if( reply?.status?.code === undefined || reply.status.code != 0 ) { return; } // errors are shown only in reply to buttons: historical behaviour
        if( reply.running?.status !== undefined )
        {
            const running = reply.running.status == '1';
            this.#enable( { start: !running, clear: !running, stop: running } );
            this.form.set_readonly( running );
            if( running ) { for( const i of this.form.inputs ) { if( i.name in ( reply.fields ?? {} ) ) { i.value = reply.fields[ i.name ]; } } }
        }
        this.#show_reply( reply );
    }
}
