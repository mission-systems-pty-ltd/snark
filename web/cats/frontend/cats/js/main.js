import { choose, config_error, listed, load, parse_query } from './config.js';
import { layout } from './layout.js';
import { panel } from './feed.js';
import { classes } from './feeds/index.js';
import { get_again } from './request.js';
import { ask, choose_button } from './dialog.js';
import { last_config, preferences, save_last_config } from './preferences.js';
import { forget_all, remember, restore } from './remembered.js';
import { default_name, file_name, from_text, shared_url, to_text } from './saved.js';
import { settings } from './settings.js';

const container = document.getElementById( 'container' );
const config_select = document.getElementById( 'config' );
const summary = document.getElementById( 'summary' );
const is_mobile = matchMedia( '(pointer: coarse) and (hover: none)' ).matches;
const menu = new settings( document.getElementById( 'menu' ), preferences, apply_preferences, {
    'save layout': () => arrangement.save(),
    'save layout as': save_as,
    'rename layout': rename,
    'delete layout': remove,
    'reset layout': () => arrangement.reset(),
    'export layout': export_layout,
    'import layout': () => import_input.click()
} );
const layout_select = document.getElementById( 'layout' );
const import_input = document.getElementById( 'import' );
const hidden_count = document.getElementById( 'hidden-count' );
const notice = document.getElementById( 'notice' );
const save_button = document.getElementById( 'save' );
const undo_button = document.getElementById( 'undo' );
const arrangement = new layout( container, on_layout );
let feeds = [];
let loading = 0; // which load is the latest one

function apply_preferences()
{
    document.documentElement.dataset.theme = preferences.theme;
    feeds.forEach( f => f.on_preferences() );
    if( !preferences.remember_values ) { forget_all(); }
    if( preferences.autosave && arrangement.changed && !arrangement.undo_state ) { arrangement.save(); }
}

function on_layout() // reset is never saved automatically: it could not be undone
{
    if( preferences.autosave && arrangement.changed && !arrangement.undo_state && !arrangement.save_failed ) { arrangement.save(); return; }
    show_layouts();
    if( arrangement.save_failed ) { say( 'layout not saved: browser storage is full or not available' ); arrangement.save_failed = false; }
    save_button.hidden = !arrangement.changed;
    undo_button.hidden = !arrangement.undo_state;
    undo_button.textContent = `undo ${ arrangement.undo_state?.what ?? '' }`;
}

function say( text ) { notice.firstElementChild.textContent = text; notice.hidden = !text; }

// ---------- layouts ----------

function show_layouts()
{
    const { names, name } = arrangement;
    if( document.activeElement !== layout_select || names.length != layout_select.options.length || layout_select.value != name )
    {
        layout_select.replaceChildren( ...names.map( n => Object.assign( document.createElement( 'option' ), { value: n, textContent: n } ) ) );
        layout_select.value = name;
    }
    layout_select.parentElement.hidden = names.length < 2;
    menu.disable( name == default_name ? [ 'rename layout', 'delete layout' ] : [] );
}

async function can_leave() // false: stay
{
    if( !arrangement.changed ) { return true; }
    const answer = await choose_button( `layout "${ arrangement.name }" has unsaved changes`, 'save', 'discard' );
    if( answer == 'save' ) { arrangement.save(); return !arrangement.changed; }
    return answer == 'discard';
}

const check_name = name => !name ? 'please give a name' : arrangement.names.includes( name ) ? `layout "${ name }" already exists` : '';

async function save_as()
{
    const { file } = arrangement;
    const name = await ask( 'save layout as', '', check_name, 'save' );
    if( name && file == arrangement.file ) { arrangement.save_as( name ); }
}

async function rename()
{
    const { file } = arrangement;
    const name = await ask( `rename layout "${ arrangement.name }" to`, arrangement.name, n => n == arrangement.name ? '' : check_name( n ), 'rename' );
    if( name && name != arrangement.name && file == arrangement.file ) { arrangement.rename( name ); }
}

async function remove()
{
    const { file } = arrangement;
    if( await choose_button( `delete layout "${ arrangement.name }"? it cannot be undone`, 'delete' ) && file == arrangement.file ) { arrangement.remove(); }
}

function export_layout() // as it is on the screen, including unsaved changes
{
    const { file, name, state } = arrangement;
    const url = URL.createObjectURL( new Blob( [ to_text( file, name, state ) ], { type: 'application/octet-stream' } ) ); // otherwise browser may add extension
    Object.assign( document.createElement( 'a' ), { href: url, download: file_name( file, name ) } ).click();
    setTimeout( () => URL.revokeObjectURL( url ), 10000 );
}

async function import_layout()
{
    const f = import_input.files[0];
    if( !f ) { return; }
    const { file } = arrangement;
    try
    {
        const { config, state } = from_text( await f.text() );
        if( file != arrangement.file ) { return; } // user has chosen another config meanwhile
        const { unknown, overridden } = arrangement.load_imported( state );
        say( [ `imported ${ f.name }, not saved yet`
             , config != file ? `it was exported from ${ config || 'unknown config' }` : ''
             , unknown.length > 0 ? `not in this config: ${ unknown.join( ', ' ) }` : ''
             , overridden.length > 0 ? `settings ignored, since they are different in ${ file }: ${ overridden.join( ', ' ) }` : '' ].filter( s => s ).join( '; ' ) );
    }
    catch( e ) { say( `${ f.name } not imported: ${ e.message }` ); }
    finally { import_input.value = ''; } // so that the same file can be chosen again
}

async function shared_layout( file ) // { state, problem }
{
    const url = shared_url( file, location.href );
    if( !url ) { return {}; }
    try { return { state: from_text( await get_again( `${ url }?_=${ Date.now() }` ) ).state }; }
    catch( e ) { return [ 403, 404 ].includes( e.status ) ? {} : { problem: `shared layout ${ url } ignored: ${ e.message }` }; }
}

// ---------- form values ----------

function init_form_values( file, f )
{
    if( !f.form ) { return; }
    f.form.on_edit = fields => { if( preferences.remember_values ) { remember( file, f.path, fields ); } };
    if( preferences.remember_values ) { f.form.mark_remembered( restore( file, f.path, f.form.named ) ); }
}

let audio = null;
function beep()
{
    try
    {
        audio ??= new AudioContext();
        const oscillator = audio.createOscillator();
        oscillator.connect( audio.destination );
        oscillator.start( 0 );
        oscillator.stop( audio.currentTime + 0.2 );
    }
    catch {} // no audio: carry on
}

function show_summary()
{
    const alerts = feeds.filter( f => !f.element.hidden && f.element.classList.contains( 'alert' ) ).length;
    const failed = container.querySelectorAll( '.failed:not(.alert)' ).length;
    const lost = container.querySelectorAll( '.lost:not([hidden])' ).length;
    summary.textContent = [ alerts > 0 ? `alerts: ${ alerts }` : '', failed > 0 ? `errors: ${ failed }` : '', lost > 0 ? `connections lost: ${ lost }` : '' ].filter( s => s ).join( ', ' );
    const hidden = feeds.filter( f => f.element.hidden ).length;
    hidden_count.textContent = hidden > 0 ? `hidden: ${ hidden }` : '';
}

function show_failure( file, text )
{
    const p = new panel( file );
    const a = ( href, title ) => Object.assign( document.createElement( 'a' ), { href, textContent: title } );
    p.show_error( text );
    p.body.append( 'see: ', a( file, file ), ', ', a( 'readme.txt', 'readme.txt' ), ', ', a( 'examples/web.frontend.json', 'examples/web.frontend.json' ) );
    arrangement.load( file, [ p ] );
}

async function open( file )
{
    const id = ++loading;
    feeds.forEach( f => f.close() );
    feeds = [];
    menu.load( feeds );
    arrangement.load( file, [] );
    say( '' );
    const shared = shared_layout( file );
    document.title = `feeds - ${ file.slice( file.indexOf( '/' ) + 1 ) }`;
    let frontend;
    try { frontend = JSON.parse( await get_again( `${ file }${ file.includes( '?' ) ? '&' : '?' }_=${ Date.now() }` ) ); }
    catch( e ) { if( id == loading ) { show_failure( file, `error reading ${ file }: ${ e.message }` ); } return; }
    if( id != loading ) { return; } // user has chosen another config meanwhile
    const { state, problem } = await shared;
    if( id != loading ) { return; }
    if( problem ) { say( problem ); }
    let loaded;
    try { loaded = load( frontend, location.hostname ); }
    catch( e ) { show_failure( file, e instanceof config_error ? e.message : `error in ${ file }: ${ e.message }` ); return; }
    const context = {
        timeout: loaded.timeout,
        preferences,
        is_mobile,
        on_change: f => { menu.update( f ); arrangement.update(); arrangement.note_settings( f ); show_summary(); },
        on_alert: ( f, on ) => { if( on && preferences.alert_beep ) { beep(); } menu.update( f ); show_summary(); },
        on_settings: f => menu.open( f )
    };
    const panels = [];
    for( const { path, config, error } of loaded.feeds )
    {
        const message = error;
        if( message === undefined )
        {
            try { const f = new classes[ config.type ]( path, config, context ); feeds.push( f ); panels.push( f ); }
            catch( e ) { const p = new panel( path ); p.show_error( e.message ); panels.push( p ); }
        }
        else { const p = new panel( path ); p.show_error( message ); panels.push( p ); }
    }
    feeds.forEach( f => init_form_values( file, f ) ); // before the first request
    menu.load( feeds );
    arrangement.load( file, panels, state );
    save_last_config( file );
    feeds.forEach( f => f.launch() );
    show_summary();
}

async function list_configs()
{
    try // directory listing produced by web server
    {
        const page = new DOMParser().parseFromString( await get_again( 'config' ), 'text/html' );
        return listed( [ ...page.querySelectorAll( 'a' ) ].map( a => a.getAttribute( 'href' ) ) ).map( f => `config/${ f }` );
    }
    catch {}
    try // web server does not list directories: optional list of file names
    {
        const names = JSON.parse( await get_again( 'config/index.json' ) );
        if( Array.isArray( names ) ) { return names.map( f => `config/${ f }` ); }
    }
    catch {}
    return [];
}

async function main()
{
    apply_preferences();
    const files = await list_configs();
    const requested = parse_query( location.search ).config;
    const file = choose( files, Array.isArray( requested ) ? requested[0] : requested, last_config(), is_mobile );
    if( !files.includes( file ) ) { files.push( file ); }
    config_select.replaceChildren( ...files.map( f => Object.assign( document.createElement( 'option' ), { value: f, textContent: f.replace( /^config\//, '' ) } ) ) );
    config_select.value = file;
    config_select.addEventListener( 'change', async () =>
    {
        const { file: previous } = arrangement, chosen = config_select.value;
        if( await can_leave() ) { open( chosen ); } else { config_select.value = previous; }
    } );
    layout_select.addEventListener( 'change', async () =>
    {
        const chosen = layout_select.value;
        if( await can_leave() ) { arrangement.select( chosen ); } else { layout_select.value = arrangement.name; }
    } );
    import_input.addEventListener( 'change', import_layout );
    notice.lastElementChild.addEventListener( 'click', () => say( '' ) );
    const header = document.querySelector( 'header' );
    new ResizeObserver( () => document.documentElement.style.setProperty( '--header', `${ header.offsetHeight }px` ) ).observe( header );
    document.addEventListener( 'visibilitychange', () => { if( !document.hidden ) { feeds.forEach( f => f.on_visible() ); } } );
    setInterval( () => { feeds.forEach( f => f.show_time() ); show_summary(); }, 1000 );
    save_button.addEventListener( 'click', () => arrangement.save() );
    undo_button.addEventListener( 'click', () => arrangement.undo() );
    await open( file );
}

main();
