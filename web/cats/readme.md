# cats

Web frontend for `snark-webframes`: replaces `web/feeds/frontend`, with the same `frontend.json` and `backend.json`.
Plain javascript (es modules): no php, no build step. The only third-party library is OpenLayers, loaded only for maps.

The name: each widget *cats* a source to the page, as in `csv-cat`, `cv-cat`, `io-cat`. On the page, a widget is called a feed.

## status

| part | state |
|---|---|
| config, requests, polling, forms, alerts, settings | done |
| all feed types: `text`, `csv`, `csv-table`, `graph`, `start_stop`, `image`, `stream`, `track`, `map` | done |
| `map.html` (port of the old `map.html`) | done |
| last seen values if connection is lost | done |
| drag and drop, resize, save layout | done |
| layouts: views and refresh settings, names, export and import, shared default | done |
| form values remembered, if chosen | done |
| import of layouts saved by the old frontend | not planned |

## try it

Tutorial: [getting started](doc/getting-started.md). Or run an example:

    examples/run text
    examples/run forms 8080

No installation is needed, only python3 and `snark-webframes`.

## install

    cmake -Dsnark_build_web=ON -Dsnark_build_web_cats=ON ...

`snark_build_web_cats` is off by default. `index.html`, `map.html`, and the directory `cats` go to `snark_web_cats_dir` (default: `/var/www/html/cats`).
The old pages in `snark_web_feeds_dir` are not affected; `config` directories are separate.
Do not install both into the same directory: web servers usually prefer `index.html` to `index.php`, i.e. cats would replace the old page (`map.html` would be overwritten, too); cmake reports an error. Open `http://<host>/cats/` or `http://<host>/cats/?config=config/<name>.json`.
Any static web server will do, including `python3 -m http.server`; pages have to be served over http, since modules do not load from `file://`.

## test

    cd test
    comma-test-run --parallel           # about 1.5 minutes
    comma-test-run                      # one suite at a time, about 9 minutes
    cd feeds && comma-test-run          # only some suites
    ./test -k 'not firefox'             # pytest directly
    ./test feeds/csv layouts/names

Requires pytest, python3-websockets, and chrome/chromium and/or firefox (run headless). Tests for a missing browser are **skipped**: see
`output/stderr.log` of suites for skipped tests.

Each subdirectory with file `expected` is a suite, run by `comma-test-run`:

- `behaviour`: config, page, polling, commands, settings, examples (also with the actual `snark-webframes`), lost connection etc: mostly differences from the old frontend
- `feeds`: feed types
- `layouts`: drag and drop, saved layouts
- `doc`: runs the snippets of `doc/*.md` with the actual `snark-webframes`, `io-publish`, and `websocketd`, as a reader would, except that ports are its own and the map needs no internet.
  Screenshots are not compared; if the page looks different, retake them: `doc/record` (all, about 8 minutes) or e.g. `doc/record lost phone`.
  Language of a snippet matters: in section `getting started`, `bash` is run as it is; `json` is feeds to add to `backend.json` (if there is `command`) or `frontend.json`; `plaintext`: terminal commands and illustrations.
  In section `widgets`, each `json` is shown on the page, with `plaintext` as the reply of the backend; documented defaults are compared with the code; options that are not documented fail the test.
  The page is in gitlab flavoured markdown and has to work in gitlab wiki: e.g. no relative links to files of the project, no empty table cells, no html; table of contents is written by hand, and tested.
- `compatibility`: scenarios (`cases.py`) replayed on cats, compared with `expected.json`, **recorded from the old frontend** by `./record`.
  Requests are compared exactly (except for the timestamp), as are content, fields, buttons, and alerts. Do not edit `expected.json` by hand.
  `cases.suite()` defines in which suite a scenario is tested; `compatibility/defaults` checks that none is missed.

Common: `common.py`, `common_layouts.py`, `driver.py` (browsers), `servers.py` (mock backends). Names of test files have to be unique: pytest requires it, if run on all the suites at once.

Suites can run in parallel: each has its own browser with a new profile, its own servers, and temporary directories. Ports of the mock servers are assigned by the system;
others (debugging ports of browsers, `snark-webframes`) are picked by `driver.free_port()` outside of the range used by the system and locked by a file for the duration of the suite.

Chrome installs default extensions into a new profile about 2 seconds after start, which aborts requests in progress (`net::ERR_ABORTED`); tests run it without extensions.
It may happen to users, too, e.g. when an extension is installed or updated; hence, in cats, an aborted poll is a lost connection,
i.e. the next poll is sent as usual; configs and other files are requested up to twice more; commands never are.
Scripts are the browser's business: the page then shows a message instead of staying blank.

## decisions

### scope

- Frontend only; the backend (`snark-webframes`, `websocketd`) stays as it is. Any change to it is to be discussed first.
- On the server: only `snark-webframes` and a standard web server. `websocketd` is required only if a config has `stream` feeds.
- Not ported, dead wood: point cloud pages and `3d.html` (they need `tcp-ws-server`, which is python 2), `c_index.html`, `feeds.js`.
- Security is left as it is: no login; `snark-webframes` listens on all interfaces and allows requests from any origin.
- Page url, e.g. `http://localhost:8080/my/custom/path`, is up to the web server. All paths in cats are relative; nothing depends on the url of the page. There are no config keys for it yet.

### compatibility

`frontend.json` and `backend.json` semantics must not change. Rules:

1. Where documentation and the old code disagree, **the code wins**: existing configs have been tuned to it.
2. Undocumented keys count, too: `hint`, `ok_label`, `ignore_size_limits`, `refresh/allow_input`, `style`, `width`, `height`, `form/dropdowns`, `websocket` as an object.
3. New config keys may be only optional additions.

Documentation vs code:

| topic | wiki or readme.txt | code, and hence cats |
|---|---|---|
| command parameter | `snark/web/feeds/command` | `web/feeds/command` |
| `ok` in a list of buttons | no command parameter | `web/feeds/command=ok` |
| `csv/alert` | alert, if out of range | ignored; use `csv/threshold_alert` |
| `text/show_lines` | number of lines | ignored; use `text/show_items` |
| `map/imagery_set` default | `Road` | `Aerial`; none, if `image` is given |
| `grid/labels/show` default | true | false |
| `fill`, `stroke` defaults | `#10a81a`, `#3aee23` | the other way around |

Exceptions, where the documented behaviour did not work at all or was plainly broken:

- `stroke_width: 0` means no stroke; all other zeros and empty values fall back to defaults, as before
- `bing_maps_key` is accepted inside a feed, too
- `extent` may be an array
- `graph/units` not given: no units (used to be `100undefined`); more values than `series`: threshold colours (used to fail)
- `host` with `https://`; `host` with path, but no port (the port used to be appended to the path)
- `${HOST}` in `websocket` is the host without `http://`

Historical behaviour kept on purpose:

- button press sends form fields twice in the same url (it is in the wiki)
- feeds with buttons are requested only by pressing a button, unless auto refresh is on
- enter key in a form with buttons presses the first button (other than clear)
- clear does not clear number fields and disables all the buttons until some field changes
- reply to `query` sets the *value* of a checkbox, not whether it is checked, i.e. `flag=false` in reply makes a checked checkbox send `flag=false`
- html, including scripts, in `text` output is rendered
- failed submit shows an error, but does not raise an alert
- `csv/threshold_alert` works even if `alert` is off
- `start_stop`: command is sent twice in the same url; replies to polls with non-zero `status/code` are ignored (some backends may reply so to anything but commands)
- `start_stop` without auto refresh is not polled, i.e. it does not know whether it is running
- default config on phones and tablets is `config/tab.frontend.json`, otherwise `config/web.frontend.json`

Bugs fixed in feed types:

- `graph`: alert, if any of the values is in an alert threshold; the last value used to decide
- `start_stop`: clear does not disable stop; failed command shows an error; reply that is not json does not stop polling
- `track`: point received before extent is known waits for it; it used to be drawn at a wrong place. Colours may be any css colours
- `image`: submit works; image is not requested twice
- grid steps too dense to see are not drawn
- map page: points with zero latitude or longitude are not the end of data

### requests

- At most 4 simultaneous polls per server: browsers allow about 6 connections, the rest is for commands. Excess polls wait. It is not a safety mechanism: other tabs may use up connections.
- A feed is never polled again until its previous poll is done, even on manual refresh.
- If the url is changed in settings while a poll is in progress, its reply is dropped and the new url is polled at once, if auto refresh is on.
- Commands (button presses) are never limited, queued, or resent by the page. They have no timeout. If there was no reply, the command may have run, and the feed says so.
- A button is ignored while its own request is pending; other buttons are not: pending start does not block stop.
- `refresh/interval: 0`: poll as soon as the previous poll is done; after a failure, in 1 second.
- `poll when tab is hidden` (settings, on by default): if off, polling pauses while the tab is hidden. Either way, overdue feeds are refreshed once it is visible. Browsers may slow down timers in hidden tabs.

### lost connection

- `keep last values when connection is lost` (settings, on by default): the feed keeps showing what was seen last, dimmed, with dashed border (red; white, if there is an alert, since the panel is red) and, instead of the usual time, `connection lost; last seen 5 s ago`, i.e. the age of the *values*. If off, the feed is cleared.
- Stale values must never look like live ones: the marks above cannot be switched off, and the alert is still raised.
- Lost connection: no reply, timeout, or http status 502, 503, 504 (proxy without backend). Other errors, e.g. 500, mean that the backend is there and its command has failed; the feed is cleared as before.
- Images: the browser does not tell why an image has not loaded, thus any failure is a lost connection.
- Streams: closed by the server, unless it was a single frame. There is no automatic reconnect, as before.

### layout

- Positions are on a grid of 20 pixels. A panel stays where it was dropped, gaps are fine. Panels in its way move down.
- A panel pushed down by another one that has grown for a while, returns to its position afterwards.
- Panels never moved are in rows, in the order of config, below those that were moved. On the first move all the visible panels get their positions.
- Drag by the panel header; on a touch screen, by the grip only, otherwise one could not scroll the page. Escape cancels. Arrow keys move the panel, if the grip is focused.
- Window too narrow: panels are shown further to the left, but their positions are kept. Up to 600 pixels wide: a single column with its own layout; dragging changes the order.
- `image`, `stream`, `track`, `map` can be resized by the bottom right corner.
- Changes are saved by `save layout` (a button in the header, shown if there are unsaved changes) or automatically, if `autosave layout` is on (off by default). Reset can be undone until the layout is saved, and is never saved automatically.
- Saved: positions, sizes, view (show, compact, hide), auto refresh, refresh interval. Not saved: url, alert, anything else in settings of feeds. Streams: only show or hide.
- Only settings changed by the user are saved, each with the value that `frontend.json` had at the time. If that value in `frontend.json` changes later, **`frontend.json` wins** for that setting, and the saved value is dropped at the next save.
- Feed hidden by a saved layout is not requested until it is shown; it raises no alerts, hence the number of hidden feeds is in the header.
- Settings are common for desktop and phone; positions and sizes are not.
- Layouts of feeds that are not in the config any more are kept.

Named layouts:

- Each config has its own layouts. `default` is always there and cannot be renamed or deleted. The selector is in the header, if there is more than one layout. The layout selected last is shown next time.
- `save layout as` makes a copy of what is on the screen; the original stays as it was saved.
- Unsaved changes: selecting another layout or config asks to save, discard, or cancel. Closing or reloading the page does not.
- If the browser cannot save (storage full or not available), the page says so, and changes stay unsaved.

Export and import:

- `export layout` saves what is on the screen, including unsaved changes, as `<config file>.layout` or `<config file>.<name>.layout`. Json, may be edited by hand.
- `import layout` replaces the current layout on the screen; it can be undone, until something else is changed, and is never saved automatically. The page reports feeds that are not in this config and settings overridden by `frontend.json`. Values that make no sense are dropped.

Shared default, optional: put an exported file next to the config, e.g. `config/web.frontend.json.layout`.

- Not `*.json`: both old and new pages would list it as a config.
- It is used as `default`, unless the user has saved their own `default`. `reset layout` goes back to it; saving right after reset discards the user's own one, i.e. later changes of the shared file will be seen.
- If absent (404 or 403), it is silently ignored; otherwise problems are shown. Not requested for configs from another server.
- To keep it from being hidden by browser or proxy cache, its url has a timestamp.

### form values

- `remember form values in this browser` (settings, **off by default**): what the user has typed is saved at once, no need to save the layout.
- Not a part of layouts, thus never exported, imported, or shared; selecting or resetting a layout does not change what is typed.
- Restored values that differ from `frontend.json` are marked until edited: a stale value may be sent by pressing a button, or, if auto refresh is on, without pressing anything.
- If the value in `frontend.json` has changed since, it wins. Values from the backend (`query`, `start_stop`) are not remembered.
- Switching it off deletes all the remembered values. Values are stored as plain text: not for passwords.

### config files

- The list comes from the directory listing of `config` produced by the web server; if not available, from `config/index.json`, optional array of file names.
- `?config=<file>` takes precedence, then the config opened last, then the default, then the first in the list.
- Query string is no longer evaluated as javascript.

### user interface

- One responsive page for desktop and phone; mobile means touch screen without hover, rather than a list of known devices.
- Captions are lowercase, including those of configured buttons. Feed names, field names, data, and submitted values are never changed.
- Dark theme by default, since configs may have colours chosen for a dark background; light and auto are in settings.
- One bad feed in a config shows an error in its own panel, without affecting the others.

### maps

- OpenLayers 10.11.0 (BSD 2-clause, see `frontend/cats/lib/ol/LICENSE.md`), full build from npm package `ol`, unmodified except for the reference to source map. The build includes its dependencies (rbush, earcut, pbf, geotiff, zarrita), which have their own licences.
- Base layer: `image`, if given; otherwise `tiles` (optional new key, url template, in `map` or at the top level); otherwise Bing, if a key is given; otherwise OpenStreetMap, with a note if `Aerial` is requested: it has no aerial imagery.
- Tiles need internet, unless `tiles` is a local server. Without them, points are still shown.
- Image is shown fully; it used to be zoomed in.
- `map.html`: same query and config as in the old frontend; layers are reordered by buttons; zooms to the whole layer, both ways; layers load in any order.

### browser storage

- Keys: `layouts[<config file>]`, `values[<config file>]`, `preferences`, `config_file`. Layouts saved before they had names (`layout[<config file>]`) are read as `default`.
- Keys start with `snark.web.frontend.` rather than with the name of the page, so that renaming or moving it loses nothing. Storage is per host and port.

## known problems in the backend

Found while working on the frontend; left alone.

- failed command: both 500 and 200 responses are sent; multi-line stderr breaks response headers
- line breaks in values of parameters allow to add parameters: `c=x%0Acommand%3Dstop`
- empty parameters are dropped; of repeated parameters only the last one is kept
- double quotes in `command` are mangled
- `snark-webframes` crashes on start, if `backend.json` has commands inside of arrays and there is no robot config
- `--dry-run` uses an undefined variable (found by reading the code)
