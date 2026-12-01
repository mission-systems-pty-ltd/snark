# cats: web widgets for live data

## table of contents

* [overview](#overview)
  * [deployment](#deployment)
  * [how it works](#how-it-works)
* [installation](#installation)
  * [build](#build)
  * [web server](#web-server)
  * [backend service](#backend-service)
  * [video service](#video-service)
* [getting started](#getting-started)
  * [step 1: set up](#step-1-set-up)
  * [step 2: first feed](#step-2-first-feed)
    * [add a feed](#add-a-feed)
    * [commands: what to watch for](#commands-what-to-watch-for)
  * [step 3: numbers](#step-3-numbers)
  * [step 4: images](#step-4-images)
  * [step 5: positions](#step-5-positions)
  * [step 6: forms](#step-6-forms)
  * [step 7: start and stop](#step-7-start-and-stop)
  * [step 8: live data](#step-8-live-data)
  * [step 9: video](#step-9-video)
  * [step 10: arrange the page](#step-10-arrange-the-page)
  * [step 11: when things go wrong](#step-11-when-things-go-wrong)
* [widgets](#widgets)
  * [configuration file](#configuration-file)
  * [options of any widget](#options-of-any-widget)
  * [text](#text)
  * [csv](#csv)
  * [csv-table](#csv-table)
  * [graph](#graph)
  * [image](#image)
  * [stream](#stream)
  * [track](#track)
  * [map](#map)
  * [start_stop](#start_stop)
  * [form](#form)
  * [grid](#grid)
  * [backend configuration](#backend-configuration)

## overview

cats shows live data of a robot, or of anything else, in a web browser: numbers, tables, graphs, images, video, positions on a map. It can also send commands back, using forms and buttons.

There is no code to write: what can be printed in a terminal can be shown on the page. Pages are described in json files, and data comes from ordinary shell commands. cats replaces the frontend of web feeds and uses the same configuration files. It is plain javascript, i.e. the server needs neither php nor any framework.

The name: each widget *cats* a source to the page, as in `csv-cat`, `cv-cat`, `io-cat`.

![the dashboard made in this tutorial](images/dashboard.png)

### deployment

![deployment diagram: web browser; on the robot: web server, snark-webframes, websocketd, sensors](images/overview.png)

| part | runs on | configuration | purpose |
|---|---|---|---|
| frontend: cats | web browser | none of its own | shows widgets, requests their data |
| web server | robot | `config/*.json`, the **frontend configuration** | any: apache, nginx, `python3 -m http.server`; serves the page, and configuration files, which say **what to show and how** |
| backend: `snark-webframes` | robot | `backend.json`, the **backend configuration** | runs **the command that produces the data** of a widget, when requested |
| `websocketd` | robot | `snark-image-frames.json` | optional, only for video: pushes images to the browser |

The two servers do not have to be on the same machine. The browser talks to both directly.

### how it works

Each widget shows a **feed**, and has the same name. Frontend and backend configurations are connected only by that name. If there is feed `battery` in the frontend configuration, then every few seconds:

1. the browser requests `http://<robot>:7000/battery`
2. `snark-webframes` runs the command of `battery` in `backend.json`
3. whatever the command has written to stdout is shown in the widget `battery`

## installation

To try things out, you need only [build](#build); then, go to [getting started](#getting-started). The rest is for deployment on a robot.

### build

`snark-webframes` is a part of snark. It needs comma and `python3` with numpy. cats is off by default:

```plaintext
mkdir -p ~/build/snark
cd ~/build/snark
cmake -Dsnark_build_web=ON -Dsnark_build_web_cats=ON ~/src/snark
make
sudo make install
```

| cmake option | default | purpose |
|---|---|---|
| `snark_build_web` | off | required for everything below |
| `snark_build_web_feeds` | on | `snark-webframes`, its service, and the old pages |
| `snark_build_web_cats` | off | cats |
| `snark_web_cats_dir` | `/var/www/html/cats` | where to install cats |
| `snark_web_feeds_dir` | `/var/www/html/feeds` | where to install the old pages |

Old pages, if any, stay as they are. cats reads the same configuration files, but from its own `config` directory: copy them there. The two cannot be installed into the same directory.

### web server

Any web server; nothing to configure. For example:

```plaintext
sudo apt install apache2
sudo cp robot.json /var/www/html/cats/config/web.frontend.json
```

Open `http://<robot>/cats/`. By default, it shows `config/web.frontend.json` (on phones and tablets: `config/tab.frontend.json`); to show another one: `http://<robot>/cats/?config=config/<name>.json`.

### backend service

`snark-webframes` is installed with a systemd service. Put its configuration in `/usr/local/etc/snark/web.backend.json`, or say where it is in `/etc/default/snark-webframes`:

```plaintext
DAEMON_ARGS="--config /usr/local/etc/robot/backend.json --publish-config /usr/local/etc/robot/publish.json"
```

```plaintext
sudo systemctl enable --now snark-webframes
sudo systemctl status snark-webframes
```

- The service does not start in your directory, so a command like `./camera` is not found. Put scripts in `/usr/local/bin` and write `"command": "camera"`, or write `"command": "cd /opt/robot && ./camera"`.
- The service runs as root, and so do the commands.
- Restart it each time you change its configuration.

> [!warning] security
> There is no login: anyone who can reach port 7000 can run any of your commands, i.e. press any button. Use it only on a network that you trust, or limit access with a firewall.

### video service

Only if you have [stream](#stream) widgets. Install [websocketd](http://websocketd.com) as `/usr/local/bin/websocketd`; snark comes with its service. It serves `ws://<robot>:8888/snark-image-frames`, which gets images from the same backend configuration; say where it is in `/usr/local/etc/websocketd/snark-image-frames.json`:

```plaintext
{
    "snark-image-frames":
    {
        "config":
        {
            "backend": "/usr/local/etc/robot/backend.json",
            "robot": "/usr/local/etc/robot/robot.json",
            "publish": "/usr/local/etc/robot/publish.json"
        }
    }
}
```

```plaintext
sudo systemctl enable --now websocketd
```

## getting started

In this section, you will build the dashboard from the picture above. The robot is simulated with a few lines of shell, so all you need is your computer.

Steps 1 and 2 (about 10 minutes) give you a working page. After that, each step adds one thing, and you can stop anywhere.

| step | you will learn |
|---|---|
| [1: set up](#step-1-set-up) | run everything from one directory, nothing to install as root |
| [2: first feed](#step-2-first-feed) | `text`, refresh |
| [3: numbers](#step-3-numbers) | `graph`, `csv-table`, thresholds, alerts |
| [4: images](#step-4-images) | `image`, grid |
| [5: positions](#step-5-positions) | `track`, `map` |
| [6: forms](#step-6-forms) | send values and commands to the robot |
| [7: start and stop](#step-7-start-and-stop) | `start_stop`, long-running processes |
| [8: live data](#step-8-live-data) | one value from a tcp stream |
| [9: video](#step-9-video) | `stream`, websocketd |
| [10: arrange the page](#step-10-arrange-the-page) | drag and drop, layouts, settings |
| [11: when things go wrong](#step-11-when-things-go-wrong) | lost connection, errors, what to check |

### step 1: set up

You need `snark-webframes` (see [build](#build)), `python3`, and a web browser. The page itself does not have to be installed.

Make a directory for the tutorial, with the page in the subdirectory `site` (change the first line, if your snark is elsewhere):

```bash
cats=~/src/snark/web/cats
mkdir -p ~/cats-tutorial/site/config
cd ~/cats-tutorial
ln -s $cats/frontend/index.html $cats/frontend/cats site/
```

The last line makes links, so there is nothing to build: cats is plain javascript.

### step 2: first feed

Create `backend.json`:

```bash
cat > backend.json <<'END'
{
    "clock":
    {
        "command": "date +%H:%M:%S"
    }
}
END
```

and `site/config/robot.json`:

```bash
cat > site/config/robot.json <<'END'
{
    "port": 7000,
    "feeds":
    {
        "clock":
        {
            "type": "text",
            "refresh": { "interval": 1 }
        }
    }
}
END
```

Start the two servers, each in its own terminal, both in `~/cats-tutorial`:

```plaintext
snark-webframes --config=backend.json --host=localhost --verbose
```

```plaintext
python3 -m http.server 8080 --bind localhost --directory site
```

Open <http://localhost:8080/?config=config/robot.json>. You should see the time, updated every second:

![clock](images/clock.png)

If something is wrong, try each half on its own. `curl http://localhost:7000/clock` tells whether the backend works; `curl http://localhost:8080/config/robot.json` tells whether the web server does.

> [!warning] security
> `snark-webframes` runs commands for anyone who can reach its port, and any web page that you visit can send requests to it.
> Hence `--host=localhost` here: without it, the port is open to your whole network.

What is what:

- `"port": 7000`: where `snark-webframes` is, on the host that the page came from. If it runs elsewhere, use `"host": "http://<host>:7000"` instead.
- `"interval": 1`: request every second. Without `refresh`, a feed is requested once, when the page is opened. Press ⟳ to request it again, or shift+⟳ to switch auto refresh on and off. While it is on, ⟳ is green.

#### add a feed

This is all you need to do to add a feed, and the rest of the tutorial is the same again and again:

1. add its command to `backend.json`
2. **restart `snark-webframes`** (it reads the config only when started)
3. add the feed to `feeds` in `robot.json`
4. reload the page

Do not forget the comma between feeds. For example, let's show the last five messages of the robot. In `backend.json`:

```json
"messages":
{
    "command": "date +'%H:%M:%S all is well'"
}
```

In `robot.json`:

```json
"messages":
{
    "type": "text",
    "text": { "show_items": 5 },
    "refresh": { "interval": 2 }
}
```

![messages](images/messages.png)

#### commands: what to watch for

Commands are run by bash, so pipes, `$( ... )`, `&&`, etc work. However:

- Use single quotes inside of commands, not double quotes: `snark-webframes` itself puts the command in double quotes. Anything more complicated is better off in a script (see [step 4](#step-4-images)).
- Do not start the command with `/`: `snark-webframes` removes it. Use `date`, not `/usr/bin/date`.
- The command has to finish. After 10 seconds it is killed; `"timeout": 30` next to `command` changes it.
- The command has to print something: **an empty reply raises an alert**.

### step 3: numbers

`graph` shows numbers as bars, the latest one on the right. In `backend.json`:

```json
"battery":
{
    "command": "date +%s | awk '{ print 12.2 + 1.5 * sin( $1 / 8 ) }'"
}
```

In `robot.json`:

```json
"battery":
{
    "type": "graph",
    "graph":
    {
        "min": 10,
        "max": 14,
        "units": "V",
        "thresholds":
        [
            { "value": 11, "color": "red", "alert": true },
            { "value": 12, "color": "orange" },
            { "value": 14, "color": "green" }
        ]
    },
    "refresh": { "interval": 1 }
}
```

A threshold applies to all the values up to and including it. Thus here: up to 11 is red and raises an **alert**, up to 12 is orange, and up to 14 is green. Above the last threshold, it is red with an alert, too.

| battery is fine | battery is low |
|---|---|
| ![battery is fine](images/battery.png) | ![battery is low: alert](images/battery-alert.png) |

An alert turns the whole panel red; the number of alerts is at the top of the page. Wait for a minute, and you will see one. To hear it, too, tick `alert beep` in settings.

To show several numbers in the same graph, see [graph](#graph).

For more than a few numbers, use `csv-table`. In `backend.json`:

```json
"motors":
{
    "command": "date +%s | awk -v OFS=, '{ for( i = 1; i < 5; ++i ) { print i, int( 1000 + 300 * sin( $1 / 9 + i ) ), int( 60 + 25 * sin( $1 / 20 + i ) ) } }'"
}
```

In `robot.json`:

```json
"motors":
{
    "type": "csv-table",
    "csv":
    {
        "fields": "motor,rpm,temperature",
        "min": ",800,",
        "max": ",,80",
        "threshold_alert": true
    },
    "refresh": { "interval": 2 }
}
```

`min` and `max` are lists with a value for each field; leave it empty, if there is no limit. Values below are orange, values above are red (`min_color`, `max_color`), and `"threshold_alert": true` makes them raise an alert.

![motors](images/motors.png)

Type `csv` takes the same options and shows the same data as plain text.

### step 4: images

A command may output an image rather than text; `content-type` tells the browser which kind. With a real camera, it would be something like:

```plaintext
"command": "cv-cat --camera 'encode=jpg;head=1' --output=no-header", "content-type": "image/jpeg"
```

In the tutorial, a script draws the picture:

```bash
cat > camera <<'END'
#!/bin/bash
date +%s.%N | awk '{
    t = $1 % 1000; x = 200 + 130 * cos( t / 3 ); y = 170 + 70 * sin( t / 3 )
    print "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 400 300\" width=\"400\" height=\"300\">"
    print "<rect width=\"400\" height=\"300\" fill=\"#7d93a8\"/><rect y=\"90\" width=\"400\" height=\"210\" fill=\"#5c6b4f\"/>"
    print "<path d=\"M 150 300 L 190 90 L 210 90 L 250 300 Z\" fill=\"#8a8577\"/>"
    print "<rect x=\"60\" y=\"60\" width=\"50\" height=\"60\" fill=\"#a8674a\"/><circle cx=\"320\" cy=\"80\" r=\"28\" fill=\"#3f6b3a\"/>"
    print "<circle cx=\"" x "\" cy=\"" y "\" r=\"14\" fill=\"#ffd23f\"/></svg>"
}'
END
chmod +x camera
```

In `backend.json`:

```json
"camera":
{
    "command": "./camera",
    "content-type": "image/svg+xml"
}
```

Scripts are looked for relative to the directory where `snark-webframes` was started.

In `robot.json`:

```json
"camera":
{
    "type": "image",
    "grid":
    {
        "x": { "min": -5, "max": 5 },
        "y": { "min": -5, "max": 5 },
        "step_length": 25,
        "labels": { "show": true }
    },
    "refresh": { "interval": 1 }
}
```

`grid` is optional: lines drawn over the image, `step_length` pixels apart. `image` is the default type, i.e. `"type": "image"` can be left out.

![camera with grid](images/camera.png)

Drag the bottom right corner of the image to resize it.

### step 5: positions

`track` draws a point over an image. The command prints `x,y`. First, make a floor plan:

```bash
cat > site/plan.svg <<'END'
<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 400 300" width="400" height="300">
    <rect width="400" height="300" fill="#e8e4d8"/>
    <path d="M 10 10 H 390 V 290 H 10 Z M 250 10 V 110 M 250 170 V 290 M 10 190 H 60 M 120 190 H 250" fill="none" stroke="#555" stroke-width="6"/>
</svg>
END
```

In `backend.json`:

```json
"position":
{
    "command": "date +%s | awk -v OFS=, '{ print 3 * cos( $1 / 5 ), 2 * sin( $1 / 5 ) }'"
}
```

In `robot.json`:

```json
"position":
{
    "type": "track",
    "track":
    {
        "image": "plan.svg",
        "extent": [ -8, -6, 8, 6 ],
        "trail": true,
        "alpha_step": 0.005
    },
    "refresh": { "interval": 1 }
}
```

- `image` is relative to the page, i.e. here, the file is `site/plan.svg`
- `extent` is what the edges of the image are in your units: `[ min x, min y, max x, max y ]`. Without it, units are pixels.
- `trail` keeps old points; with `alpha_step`, they fade. It is subtracted from opacity 10 times a second, i.e. here, points disappear in 20 seconds.

![position](images/position.png)

`map` is similar, but the command prints `longitude,latitude` in degrees. In `backend.json`:

```json
"gps":
{
    "command": "date +%s | awk -v OFS=, -v OFMT=%.6f '{ print 151.1937 + 0.001 * cos( $1 / 5 ), -33.8901 + 0.001 * sin( $1 / 5 ) }'"
}
```

In `robot.json`:

```json
"gps":
{
    "type": "map",
    "map":
    {
        "imagery_set": "Road",
        "follow": true,
        "trail": true
    },
    "refresh": { "interval": 1 }
}
```

Mind the order: longitude first. `OFMT=%.6f` is there since awk prints only 6 digits by default, which in degrees is about 100 metres. `follow` keeps the latest point in the centre.

![gps](images/gps.png)

By default, the map comes from OpenStreetMap, i.e. the browser needs internet. Without it, you can use your own tile server (`"tiles": "http://<host>/{z}/{x}/{y}.png"`) or an image with `extent`, as in `track`. Aerial imagery needs either tiles or a bing maps key.

### step 6: forms

So far, the robot talked to us. Any feed can have a form, which talks to the robot. Its fields and the button pressed are written to **stdin** of the command, one `<name>=<value>` per line:

```plaintext
joint=elbow
angle=45
speed=0.5
careful=true
web/feeds/command=move
```

A script for a robotic arm that remembers where it was told to go:

```bash
cat > arm <<'END'
#!/bin/bash
input=$( cat )
function get() { sed -n "s|^$1=||p" <<< "$input" | tail -n1; }
case "$( get web/feeds/command )" in
    move)
        grep -E '^(angle|speed)=' <<< "$input" > arm.state
        echo "moving $( get joint ) to $( get angle ) degrees"
        [[ "$( get careful )" == true ]] && echo "carefully"
        ;;
    query) cat arm.state ;;
esac
exit 0
END
chmod +x arm
```

In `backend.json`:

```json
"arm":
{
    "command": "./arm"
}
```

In `robot.json`:

```json
"arm":
{
    "type": "text",
    "form":
    {
        "fields":
        {
            "joint": [ "shoulder", "elbow", "wrist" ],
            "angle": 45,
            "speed": 0.5,
            "careful": true
        },
        "dropdowns": [ "joint" ],
        "buttons": { "show": [ "move", "query", "clear" ] }
    }
}
```

![arm](images/arm.png)

The kind of field depends on its value:

| value | field | sent |
|---|---|---|
| `"text"` or `""` | text | as it is; empty ones are dropped |
| `45` | number | as it is |
| `true`, `false` | tickbox | `true` if ticked, otherwise nothing |
| `[ "a", "b" ]`, name listed in `dropdowns` | choice | the chosen one |
| `[ "a", "b" ]` or `{ ... }`, otherwise | a field for each element | `name[0]`, `name[1]`, or `name/key` |

Buttons:

- `"show": true`: `submit` and `clear`. For `submit`, no `web/feeds/command` is sent. `"ok_label": "go"` (next to `form`) changes its caption.
- `"show": [ ... ]`: your own buttons. The name of the button is what is sent as `web/feeds/command`.
- `query` is special: if the reply has lines `<name>=<value>`, it fills the fields. Press `move`, change the angle, press `query`, and the angle is back. It does not work for choices and tickboxes.
- `clear` is special, too: it clears the form and sends nothing. Numbers stay.

A feed with buttons is requested only when a button is pressed, unless `auto` refresh is on.

> [!warning] untrusted input
> Treat fields as untrusted: never `eval` them or paste them into a command without quotes. Here, the script only compares and prints them.

### step 7: start and stop

`start_stop` is for something that keeps running, e.g. logging. Press `start`, and the command gets `command=start` in stdin (here, without `web/feeds/`), plus the fields. It replies with json:

```plaintext
{
    "status": { "code": 0, "message": "logging" },
    "running": { "status": 1 },
    "fields": { "name": "test" },
    "output": "20 lines"
}
```

- `status`: `code` other than 0 is an error; `message` is shown either way
- `running`: 1 or 0; enables either `stop` or `start`
- `fields`, optional: values to show while it is running, e.g. if it was started by somebody else
- `output`, optional: text to show

The same command is also polled, without `command=...`, to find out whether it is running. The script:

```bash
cat > logger <<'END'
#!/bin/bash
input=$( cat )
function get() { sed -n "s|^$1=||p" <<< "$input" | tail -n1; }
function reply() { echo '{ "status": { "code": '$1', "message": "'$2'" }, "running": { "status": '$3' }, "fields": { "name": "'$4'" }, "output": "'$5' lines" }'; }
function running() { [[ -e logger.pid ]] && kill -0 -- -$( cat logger.pid ) 2>/dev/null; }
function lines() { [[ -e "$1.log" ]] && wc -l < "$1.log" || echo 0; }
name=$( cat logger.name 2>/dev/null )
case "$( get command )" in
    start)
        running && { reply 1 "already running" 1 "$name" "$( lines "$name" )"; exit; }
        name=$( get name )
        [[ "$name" =~ ^[a-z0-9-]+$ ]] || { reply 1 "name: letters, digits, and dashes only" 0 "" 0; exit; }
        echo "$name" > logger.name
        setsid bash -c 'echo $$ > logger.pid; while true; do date +%Y%m%dT%H%M%S; sleep 0.5; done' > "$name.log" 2>/dev/null < /dev/null &
        sleep 0.2
        ;;
    stop) running && kill -- -$( cat logger.pid ); rm -f logger.pid ;;
esac
running && reply 0 logging 1 "$name" "$( lines "$name" )" || reply 0 stopped 0 "$name" "$( lines "$name" )"
END
chmod +x logger
```

Two things matter here, whatever you run:

- The process has to be detached (`setsid`, `&`) with its stdin, stdout, and stderr redirected; otherwise, `snark-webframes` waits for it.
- The name becomes a part of a file name, so anything unexpected is refused.

In `backend.json`:

```json
"log":
{
    "command": "./logger"
}
```

In `robot.json`:

```json
"log":
{
    "type": "start_stop",
    "form": { "fields": { "name": "test" } },
    "refresh": { "interval": 2, "auto": true }
}
```

![log, running](images/log.png)

Keep auto refresh on: without it, the page does not know whether the process is running.

### step 8: live data

Sensors usually publish a stream that never ends, whereas a feed needs one value at a time. Run a pretend sensor in another terminal; it publishes `time,temperature,humidity`:

```plaintext
while true; do date +%Y%m%dT%H%M%S,%s | awk -F, -v OFS=, '{ print $1, 20 + $2 % 10, 60 }'; sleep 0.2; done | io-publish tcp:4567 --cache-size 1
```

Tell `snark-webframes` where it is, in `publish.json`:

```bash
cat > publish.json <<'END'
{
    "temperature": { "address": "localhost", "port": 4567 }
}
END
```

In `backend.json`:

```json
"temperature":
{
    "command": "cut -d, -f2",
    "head": 1
}
```

In `robot.json`:

```json
"temperature":
{
    "type": "text",
    "style": "font-size:40px;color:yellow",
    "refresh": { "interval": 1 }
}
```

From now on, start `snark-webframes` as:

```plaintext
snark-webframes --config=backend.json --publish-config=publish.json --host=localhost --verbose
```

![temperature](images/temperature.png)

Since `publish.json` has an address for `temperature`, `snark-webframes` connects to it and pipes the data to the command. Details:

- `"head": 1` takes one line and disconnects. Without it, the request would time out; with `head -n1` in the command instead, it would wait for one more line.
- For binary data, add `"binary": "t,2d"` or `"size": 24` to `publish.json`; then `head` counts packets.
- If the name in `publish.json` differs, add `"xpath": "sensors/weather/data"` to the feed in `backend.json`.
- `--robot-config` is a second file with the same contents: what is not in `publish.json` is looked up there.
- Commands that have an address get the data in stdin rather than the form.

### step 9: video

Polling images is fine for one or two frames per second. For video, use `stream`: frames are pushed over a websocket by [websocketd](http://websocketd.com), a small program that runs a script and sends each line of its output to the browser. A line is an image as data uri:

```bash
cat > video <<'END'
#!/bin/bash
[[ "$QUERY_STRING" =~ count=([0-9]+) ]] && count=${BASH_REMATCH[1]} || count=0
for (( i = 0; count == 0 || i < count; ++i )); do
    echo "data:image/svg+xml;base64,$( ./camera | base64 -w 0 )"
    sleep 0.1
done
END
chmod +x video
```

Run it in another terminal:

```plaintext
websocketd --port=8888 --address=localhost ./video
```

A stream does not need anything in `backend.json`. In `robot.json`, add the address, next to `port`:

```plaintext
"websocket": "ws://${HOST}:8888/",
```

and the feed:

```json
"video":
{
    "type": "stream",
    "stream": { "autoplay": true }
}
```

![video](images/video.png)

`${HOST}` is replaced with the host of the feeds. Without `autoplay`, a single frame is requested (`count=1` in the script); shift+⟳ starts and stops the stream.

For real cameras, snark has an endpoint that does all this, `snark-image-frames`; it uses the same `backend.json`.

### step 10: arrange the page

**Move** a panel by dragging its header. Panels snap to a grid, and those in the way move down. From the keyboard: tab to the grip (⠿) and use arrow keys.

![dragging a panel](images/drag.png)

**Panel buttons**: ⠿ move, ⟳ refresh, ⚙ settings of this feed, – compact (only the header), × close. The number of closed panels is at the top of the page; bring one back in settings, by changing its `view` to `show`.

**Save**: once something has changed, `save layout *` appears at the top of the page. It saves positions, sizes, what is hidden or compact, and refresh settings, in your browser. To have it saved all the time, tick `autosave layout` in settings.

**Settings** (the button at the top right):

![settings](images/settings.png)

- The first group of buttons applies to all the feeds.
- The second group is **layouts**. `save layout as` makes another one, e.g. `driving` and `maintenance`; then, a selector appears at the top of the page. `export layout` and `import layout` move them between browsers. `reset layout` goes back to the original, and can be undone.
- Tickboxes: what they do is in [readme](https://gitlab.com/orthographic/snark/-/blob/master/web/cats/readme.md#decisions).
- Below, there is a section for each feed. Its name is green, if auto refresh is on, and red, if there is an alert.

**Share**: to give everyone the same arrangement, export your layout as a file and put it next to the config:

```plaintext
mv ~/Downloads/robot.json.layout ~/cats-tutorial/site/config/robot.json.layout
```

It is what people get until they save their own.

**frontend.json wins**: if you later change, e.g., the refresh interval in `robot.json`, it overrides the interval saved in anybody's layout.

**On a phone**, panels are in a single column, with its own layout. Drag by the grip, so that you can still scroll.

![on a phone](images/phone.png){width=300}

**Several pages**: each `*.json` in `site/config` is a page. If there is more than one, choose at the top of the page, or give it in the url: `http://localhost:8080/?config=config/<file>.json`.

**Nested names**: feeds may be grouped, e.g. `{ "arm": { "left": { "command": ... } } }` in `backend.json` is the feed `"arm/left"` in `frontend.json`.

### step 11: when things go wrong

Stop `snark-webframes` (ctrl+c) and look at the page:

![connection lost](images/lost.png)

The last values stay on the screen, but they are dimmed, and instead of the usual time, there is `connection lost; last seen ... ago`. The border is dashed. Also, an alert is raised, i.e. the panel turns red, unless the feed has `"alert": false`. Start `snark-webframes` again, and they come back without reloading the page. If you would rather not see old values, untick `keep last values when connection is lost` in settings.

A feed whose command fails is different: there is a reply, and it is an error. The feed is cleared and raises an alert.

What to check:

| problem | likely reason |
|---|---|
| the page is blank or says it has not loaded | opened as `file://...`; it has to come from a web server |
| error reading `config/robot.json` | a missing or extra comma; `python3 -m json.tool site/config/robot.json` shows where. Comments are not allowed, in `backend.json` either |
| one panel shows an error | a wrong option in that feed, e.g. `type` |
| all the feeds: connection lost | `snark-webframes` is not running, wrong `host` or `port`, firewall |
| only one feed is red | `curl -i http://localhost:7000/<feed>`: 404: not in `backend.json`, or `snark-webframes` was not restarted; 500: the command has failed, see the message; empty: nothing was printed |
| works in terminal, but not on the page | see [commands: what to watch for](#commands-what-to-watch-for); also, a different directory or `PATH` |
| reply comes after 10 seconds as an error | the command does not finish; for streams, use [`head`](#step-8-live-data) |
| the page opened on another computer shows no data | `--host=localhost` (allows only this computer), or `"host": "http://localhost:7000"` in `robot.json`: `localhost` is the computer **with the browser**; use `port` instead |
| the list of configs is incomplete | the web server does not list directories; put file names in `config/index.json`, e.g. `[ "robot.json" ]` |
| changes of `robot.json` are not seen | reload the page |

Look at the terminal of `snark-webframes --verbose`, too: it shows every request.

## widgets

This section describes the purpose and the frontend configuration of each type of widget. Keys in the tables are paths: `graph/min` means `"graph": { "min": ... }`.

| type | purpose |
|---|---|
| [text](#text) | text, e.g. status messages or a single big number |
| [csv](#csv) | csv as plain text, values out of range in colour |
| [csv-table](#csv-table) | csv as a table, values out of range in colour |
| [graph](#graph) | history of one or several numbers |
| [image](#image) | image, e.g. of a camera |
| [stream](#stream) | video |
| [track](#track) | position on an image, e.g. a floor plan |
| [map](#map) | position on a map |
| [start_stop](#start_stop) | start and stop a long-running process, e.g. logging |

Any of them, except `stream`, may have a [form](#form).

### configuration file

Each `*.json` file in `config` is a page. Comments are not allowed. For example:

```plaintext
{
    "host": "http://robot:7000",
    "feeds":
    {
        "battery": { "type": "graph" },
        "arm/status": { "type": "text" }
    }
}
```

| key | default | meaning |
|---|---|---|
| `host` | host of the page | where `snark-webframes` is, e.g. `http://robot:7000`, `robot:7000`, or `robot` |
| `port` | `7000` | port of `snark-webframes`, if `host` has none. Either `host` or `port` has to be given |
| `timeout` | `60000` | for how long to wait for reply, milliseconds |
| `websocket` | none | url for [stream](#stream) |
| `tiles` | none | url template of map tiles for [map](#map) |
| `bing_maps_key` | none | key for [map](#map) |
| `feeds` | none | widgets, in the order shown on the page. The name of a widget is the name of the feed in the backend configuration |

### options of any widget

| key | default | meaning |
|---|---|---|
| `type` | `image` | `text`, `csv`, `csv-table`, `graph`, `image`, `stream`, `track`, `map`, `start_stop` |
| `refresh/interval` | `2` | seconds; 0: as fast as possible |
| `refresh/auto` | `true`, if `refresh/interval` is given and is not 0 | refresh automatically |
| `refresh/allow_input` | `false` | fields of the [form](#form) can be edited while auto refresh is on |
| `url` | `host/name` | where to get the data from, if not from `host` |
| `alert` | `true` | alert, if there is no reply, the reply is an error, or is empty |
| `hint` | none | text at the top of the widget, may have html |
| `width` | `400` | width of a widget with a form, pixels |
| `form` | none | see [form](#form) |

`refresh`, `alert`, `hint`, `width`, and `form` do not apply to `stream`.

### text

Purpose: show text, e.g. status messages or a single big number.

```json
"status":
{
    "type": "text",
    "text": { "show_items": 5 },
    "style": "font-size:20px;color:yellow",
    "refresh": { "interval": 1 }
}
```

The command prints text. It may have html, e.g. links:

```plaintext
all is well
```

| key | default | meaning |
|---|---|---|
| `text/show_items` | `1` | how many latest replies to show |
| `style` | none | css style of the text; not applied, if the widget has buttons |
| `height` | none | minimum height of the text, pixels; if the widget has buttons: maximum height, by default 100 |

![text](images/messages.png)

### csv

Purpose: show csv as plain text, with values that are out of range in colour.

```json
"motors-csv":
{
    "type": "csv",
    "csv":
    {
        "fields": "motor,rpm,temperature",
        "min": ",800,",
        "max": ",,80",
        "min_color": "orange",
        "max_color": "red",
        "threshold_alert": true
    },
    "refresh": { "interval": 2 }
}
```

The command prints one or several lines of csv:

```plaintext
1,900,50
2,1100,75
```

| key | default | meaning |
|---|---|---|
| `csv/fields` | none | heading: comma-separated names of fields |
| `csv/min` | none | comma-separated minimums, one per field; empty: no limit |
| `csv/max` | none | same for maximums |
| `csv/min_color` | `orange` | colour of values below minimum |
| `csv/max_color` | `red` | colour of values above maximum |
| `csv/threshold_alert` | `false` | alert, if any of the values is out of range |
| `csv/show_items` | `1` | how many latest replies to show |

![csv](images/csv.png)

### csv-table

Purpose: same as [csv](#csv), but as a table, a column per field. The command and the options are the same as those of `csv`, and also:

```json
"motors-table":
{
    "type": "csv-table",
    "csv":
    {
        "fields": "motor,rpm,temperature",
        "min": ",800,",
        "max": ",,80",
        "threshold_alert": true
    },
    "refresh": { "interval": 2 }
}
```

```plaintext
1,900,50
2,1100,75
```

| key | default | meaning |
|---|---|---|
| `csv/html` | `false` | values may have html, e.g. links |

![csv-table](images/motors.png)

### graph

Purpose: show the history of one or several numbers as bars, the latest on the right.

```json
"voltage":
{
    "type": "graph",
    "graph":
    {
        "min": 10,
        "max": 14,
        "units": "V",
        "thresholds":
        [
            { "value": 11, "color": "red", "alert": true },
            { "value": 12, "color": "orange" },
            { "value": 14, "color": "green" }
        ]
    },
    "refresh": { "interval": 1 }
}
```

The command prints a number, or several numbers separated by commas:

```plaintext
12.5
```

| key | default | meaning |
|---|---|---|
| `graph/min` | `0` | bottom of the graph |
| `graph/max` | `100` | top of the graph |
| `graph/units` | none | shown after the value |
| `graph/thresholds` | none | list of `value`, `color`, and, optionally, `alert`; applies to the values up to and including `value`. Values above the last one are red and raise an alert |
| `graph/series` | none | list of `name` and `color`, if the command prints several numbers; these colours override thresholds. Names are only for reference |

![graph](images/battery.png)

Several numbers, e.g. `20,30`:

```json
"speed":
{
    "type": "graph",
    "graph":
    {
        "max": 60,
        "series": [ { "name": "left", "color": "yellow" }, { "name": "right", "color": "cyan" } ]
    },
    "refresh": { "interval": 1 }
}
```

### image

Purpose: show an image, e.g. of a camera.

```json
"front-camera":
{
    "type": "image",
    "grid": { "x": { "min": -5, "max": 5 }, "y": { "min": -5, "max": 5 }, "labels": { "show": true } },
    "refresh": { "interval": 1 }
}
```

The command prints an image in any format that browsers support. Its `content-type` has to be given in the [backend configuration](#backend-configuration), e.g. `image/jpeg`.

| key | default | meaning |
|---|---|---|
| `grid` | none | lines drawn over the image, see [grid](#grid) |
| `ignore_size_limits` | `false` | show in the original size, even if it is wider than the page |

![image](images/camera.png)

### stream

Purpose: show video. Images are pushed by the server rather than requested one by one.

```json
"front-video":
{
    "type": "stream",
    "stream": { "autoplay": true }
}
```

It also needs the address at the top level of the configuration file:

```plaintext
"websocket": "ws://${HOST}:8888/snark-image-frames"
```

`${HOST}` is replaced with `host`, or, if not given, with the host of the page. The server sends images as data uris, one per message. See also [video service](#video-service) and [step 9](#step-9-video).

| key | default | meaning |
|---|---|---|
| `stream/autoplay` | `false` | start when the page is opened; otherwise, show a single image |
| `url` | `websocket` with `xpath` | full url, if the stream comes from elsewhere |
| `xpath` | name of the widget | which feed to ask the server for |
| `grid` | none | lines drawn over the image, see [grid](#grid) |

![stream](images/video.png)

### track

Purpose: show position on an image, e.g. a floor plan.

```json
"robot-position":
{
    "type": "track",
    "track":
    {
        "image": "plan.svg",
        "extent": [ -8, -6, 8, 6 ],
        "trail": true,
        "alpha_step": 0.005
    },
    "refresh": { "interval": 1 }
}
```

The command prints `x,y`:

```plaintext
1.5,-2
```

| key | default | meaning |
|---|---|---|
| `track/image` | none | url of the image, relative to the page |
| `track/extent` | none | coordinates of the edges of the image: `[ min x, min y, max x, max y ]`, same as a comma-separated string, or url of a csv or world file. Not given: coordinates are pixels from the top left corner |
| `track/trail` | `false` | keep old points |
| `track/alpha_step` | `0` | fade: how much to subtract from the opacity of points on each redraw; 0 to 1 |
| `track/draw_interval` | `100` | redraw interval, milliseconds |
| `track/radius` | `5` | radius of points, pixels |
| `track/fill` | `#3aee23` | colour of points, any css colour |
| `track/stroke` | `#10a81a` | colour of the outline of points |
| `track/stroke_width` | `2` | width of the outline, pixels; 0: no outline |
| `track/scale` | `100` | size of the image, percent |
| `grid` | none | lines drawn over the image, see [grid](#grid) |

![track](images/position.png)

### map

Purpose: show position on a map.

```json
"robot-gps":
{
    "type": "map",
    "map":
    {
        "imagery_set": "Road",
        "follow": true,
        "trail": true
    },
    "refresh": { "interval": 1 }
}
```

The command prints `longitude,latitude` in degrees, longitude first. If `map/image` is given, see `map/extent`.

```plaintext
151.193700,-33.890100
```

| key | default | meaning |
|---|---|---|
| `map/imagery_set` | `Aerial` | `Aerial`, `AerialWithLabels`, or `Road`; aerial images need `map/bing_maps_key`. Default, if `map/image` is given: none |
| `map/bing_maps_key` | `bing_maps_key` of the file | bing maps key |
| `map/tiles` | `tiles` of the file | url template of tiles, e.g. `http://robot/tiles/{z}/{x}/{y}.png` |
| `map/follow` | `false` | keep the latest point in the centre |
| `map/image` | none | url of the image, relative to the page |
| `map/extent` | none | for `map/image`: as in [track](#track), except that if it is in a file, it is in degrees, and so are positions; otherwise, positions are in the units of `map/extent`, or, if not given, in pixels from the bottom left corner |
| `map/trail` | `false` | keep old points |
| `map/alpha_step` | `0` | fade: how much to subtract from the opacity of points on each redraw; 0 to 1 |
| `map/draw_interval` | `100` | redraw interval, milliseconds |
| `map/radius` | `5` | radius of points, pixels |
| `map/fill` | `#3aee23` | colour of points, any css colour |
| `map/stroke` | `#10a81a` | colour of the outline of points |
| `map/stroke_width` | `2` | width of the outline, pixels; 0: no outline |

What is shown under the points: `map/image`, if given; otherwise `tiles`; otherwise bing maps, if there is a key; otherwise OpenStreetMap. The last two need internet.

![map](images/gps.png)

### start_stop

Purpose: start and stop a long-running process, e.g. logging, and show whether it is running.

```json
"recorder":
{
    "type": "start_stop",
    "form": { "fields": { "name": "test" } },
    "refresh": { "interval": 2, "auto": true }
}
```

The command gets `command=start` or `command=stop`, and the fields, in stdin; when polled, only the fields. It prints json, of which only `status` is required:

```plaintext
{
    "status": { "code": 0, "message": "recording" },
    "running": { "status": 1 },
    "fields": { "name": "test" },
    "output": "20 lines"
}
```

| key | default | meaning |
|---|---|---|
| `form/fields` | none | see [form](#form) |
| `form/buttons/show` | `[ "start", "stop", "clear" ]` | which buttons to show; `clear` is not shown by default, if there are no fields |

For what the json means and for an example of a script, see [step 7](#step-7-start-and-stop). Keep auto refresh on: otherwise, the widget does not know whether the process is running.

![start_stop](images/log.png)

### form

Purpose: send values and commands to the backend. It is not a widget type, but a part of any widget, except `stream`.

```json
"arm-control":
{
    "type": "text",
    "form":
    {
        "fields": { "joint": [ "shoulder", "elbow" ], "angle": 45, "comment": "", "careful": true },
        "dropdowns": [ "joint" ],
        "buttons": { "show": [ "move", "query", "clear" ] }
    }
}
```

The command gets the fields and the button in stdin, as `<name>=<value>` lines, and prints whatever the type of the widget expects:

```plaintext
moving
```

| key | default | meaning |
|---|---|---|
| `form/fields` | none | name and initial value of each field. Text, number, or tickbox, depending on the value. Lists and nested objects become several fields, e.g. `pose/x` or `list[0]` |
| `form/dropdowns` | none | names of fields that are lists to choose from |
| `form/buttons/show` | `false` | `true`: submit and clear; list: these buttons; `false`: no buttons, i.e. fields are sent with each refresh and are folded under `input fields` |
| `ok_label` | `submit` | caption of the submit button |

What is sent, and which buttons are special: see [step 6](#step-6-forms).

![form](images/arm.png)

### grid

Purpose: draw axes and grid lines with coordinates over `image`, `stream`, or `track`. The grid is drawn, if `grid` is given, even if empty.

```json
"camera-with-grid":
{
    "type": "image",
    "grid":
    {
        "x": { "min": -5, "max": 5, "step": 1 },
        "y": { "min": -5, "max": 5, "step": 1 },
        "grid_lines": { "color": "yellow" },
        "labels": { "show": true }
    }
}
```

| key | default | meaning |
|---|---|---|
| `grid/x/min` | `0` | x at the left edge of the image |
| `grid/x/max` | `10` | x at the right edge |
| `grid/x/step` | `1` | distance between ticks and between grid lines |
| `grid/x/color` | `rgba(255, 0, 0, 0.5)` | colour of the axis |
| `grid/y/min` | `0` | y at the bottom edge of the image |
| `grid/y/max` | `10` | y at the top edge |
| `grid/y/step` | `1` | distance between ticks and between grid lines |
| `grid/y/color` | `rgba(0, 255, 0, 0.5)` | colour of the axis |
| `grid/axis_width` | `2` | width of axes, pixels |
| `grid/step_length` | `5` | length of ticks, pixels each way |
| `grid/x_offset` | `0` | shift of the grid, pixels |
| `grid/y_offset` | `0` | shift of the grid, pixels |
| `grid/grid_lines/show` | `true` | show grid lines |
| `grid/grid_lines/color` | `rgba(100, 100, 100, 0.4)` | colour of grid lines |
| `grid/grid_lines/width` | `1` | width of grid lines, pixels |
| `grid/labels/show` | `false` | show coordinates |
| `grid/labels/color` | `rgba(0, 0, 0, 0.9)` | colour of coordinates |
| `grid/labels/font` | `18px sans-serif` | font of coordinates |

### backend configuration

Same for all the types of widgets:

| key | default | meaning |
|---|---|---|
| `command` | none | bash command, prints the data |
| `content-type` | `text/plain` | type of the data, e.g. `image/jpeg` |
| `timeout` | `10` | seconds |
| `head` | none | number of lines or packets to take, if the data comes from `publish.json` or robot config |
| `xpath` | name of the feed | where to look in `publish.json` and robot config |

See also: [commands: what to watch for](#commands-what-to-watch-for), [step 8: live data](#step-8-live-data).

For more examples, see [examples](https://gitlab.com/orthographic/snark/-/tree/master/web/cats/examples); to run one: `web/cats/examples/run <name>`. For why things are the way they are, see [readme](https://gitlab.com/orthographic/snark/-/blob/master/web/cats/readme.md).
