# SmartEV Mission Replay (web)

A static page that replays a SmartEV run from its telemetry CSV. It is plain
HTML, CSS and JavaScript with no libraries, no build step and no server.

## Use

```sh
./run.sh --web          # runs the simulation, writes data/telemetry.csv, opens the page
```

or run `./run.sh --csv` and open `ui/web/index.html` in Firefox, Chrome or
Edge directly from disk (double-click, or `xdg-open ui/web/index.html`).

1. **Open telemetry CSV**: choose `data/telemetry.csv` (any `telemetry*.csv`
   from `data/` or `logs/` also works, including files from older versions).
2. **Add run log** (optional): choose `logs/run.log` from the same run. The
   event log then shows every message of the run, and the map shows the planned
   route and closed roads. Without it, events are derived from changes in the
   telemetry and the page says so.

A browser does not allow a page opened from disk to read files on its own,
so the CSV has to be chosen in the file dialog. The files are read locally;
nothing is uploaded.

## Controls

| Control | Action |
|---|---|
| play/pause button, `space` | start or stop the replay |
| step buttons, `<-` `->` | one second back or forward (pauses) |
| first/last buttons, `Home` `End` | jump to the start or the end |
| slider, coloured state timeline, a chart, an event | jump to that second |
| Speed | 0.5 to 16 seconds of drive per real second |

All cards, charts, the map and the event log show the selected second. A
value that is not in the file is shown as **N/A**; an empty value written by
the simulation (for example a temperature without a valid reading) is shown
as "no reading" or "range lost", never as 0.

## Checks on the file

The page refuses a file and explains why, with line numbers, when:

- it is empty, has only a header, or is not text;
- the header has no `time`, `state`, `speed_kmh` or `target_kmh` column (for
  example `gps.csv` or an HTML page);
- a row has a different number of fields than the header;
- a number column holds text, or `time` is not a whole number that increases;
- a quoted field is never closed.

A refused file does not replace the replay that was open before. Unknown
extra columns are ignored, so later versions of the CSV still load.

## Files

| File | Purpose |
|---|---|
| `index.html` | Layout |
| `style.css` | Dark theme |
| `app.js` | CSV reader, validation, replay, charts (canvas), map, event log |

The page cannot send anything to the simulation; see
`report/UI_ARCHITECTURE.md`.
