# The bridge's SD log

With a microSD card in its TF slot, the bridge records its wired link to the robot on the card: every frame the robot sends that the bridge accepts, every frame the bridge sends (command frames, and calibration sets in setup mode), each with the bridge's time, its decoder's accepted and rejected counts once a second when they change, and the log's own events. It records in WiFi drive and in setup mode, at full rate whether or not a handheld is joined. The handheld's [session log](handheld.md#session-logs) stays the primary log; the bridge's is the complete record of the wire, for power, gait and fault investigation. Both are session logs (`.splog`, openspec `session-log`) and convert with the same tool.

Without a card the bridge does nothing and warns of nothing. Logging never delays command frames: when the card cannot keep up, records are dropped and counted, never the link.

## The card

- **A microSD card of 32 GB or less, formatted FAT32** (FAT16 works too). Cards above 32 GB come formatted exFAT, which the bridge cannot read: reformat one as FAT32 on a computer, or use a smaller card. The bridge never formats, repairs or rewrites a card.
- Insert it before power-up or while the bridge runs: a card inserted while running starts a new file within 5 s, and one pulled out shows the log as absent within 5 s. Neither restarts the bridge or stops the robot.
- The bridge writes at least once a second and commits the file every 2 s. When the card is pulled out or the bridge's power is cut, and the card's volume still mounts and the file still reads afterwards, the file holds everything up to its last commit: at most the last 2 s are lost. A cut that falls during a write to the card can instead damage the file or the whole volume, and then nothing in it is promised. After one, check the card on a computer (`fsck.vfat -n` on Linux, `chkdsk` on Windows) before using it again. A card whose volume no longer mounts shows `SD ERROR` on the bridge and is left as it is.

## The files

The files are in `Spooder/logs/` at the card's root, named `bridge-NNNNNN.splog`: `NNNNNN` is the session number in six digits. The bridge's clock is not set, so each file takes the highest number among the bridge files already in that folder, plus one (1 on an empty card); a card from another bridge carries on from its highest number. The bridge never overwrites, renames or deletes a file. Other files on the card, the handheld's `handheld-NNNNNN.splog` copied into the same folder among them, are left alone and not counted.

A file takes about 25 MB an hour (about 126 records a second). It stops at 64 MiB, about 2.6 hours: the bridge ends it and carries on in the next number, losing no record between the two. Once number 999999 is taken, the bridge logs nothing more on that card and shows `SD NAMES USED`; move the files off it.

## The screen

| Shown | Means |
| --- | --- |
| A green dot at the right of every page's header | A file is being written. |
| `SD NONE`, grey, on the link page | No card (or a card pulled out). |
| `SD 000013 2.4M`, green | Recording file 13, now 2.4 MiB. |
| `SD 000013 DROP 25`, amber | Recording file 13, but 25 records were dropped since it started (the card stalled for longer than the bridge can hold, about 4.6 s). Above 99 the line shows the number alone, without the file's number, for example `SD DROP 612`. |
| `SD FULL`, amber | The card has no room left: the file holds everything written before, and nothing more is written until the card is replaced. |
| `SD ERROR`, amber | The card is not FAT16 or FAT32, or a write or the start of a file failed while the card still answers. The bridge does not try again until the card is removed. |
| `SD NAMES USED`, amber | Session number 999999 is taken on this card. |

The log line shares the telemetry age's row on the link page. In setup mode the setup screen shows the same line, with the same words and colours, as its last line. The log's state is never in the status strip and never in a fault colour. See [Screenshots](screenshots.md#the-bridge-screen).

The bridge's console (`mise run monitor-bridge`) names what the log does: `SD log: card mounted, <size> MB`, `SD log: recording Spooder/logs/bridge-NNNNNN.splog`, and each change of state (`SD log: no card`, `card full`, `card error`, `names used up`), or `SD log: card holds no FAT16/FAT32 volume` for an exFAT or unformatted card. Before a deliberate restart it says `SD log: stopped for a restart` once the file has ended, or `SD log: the file did not end within 1500 ms` when the card was too slow (that file reads as cut off).

## Converting a log

1. Take the card out of the bridge (or cut the bridge's power first) and put it in a computer.
2. Copy the `.splog` files from `Spooder/logs/`.
3. Convert each with `spooder-log` (built by `mise run desktop-build` to `build/desktop/spooder-log`):

   ```sh
   build/desktop/spooder-log bridge-000013.splog
   ```

   It writes CSV files beside the log (or into `-o <dir>`), as for a handheld log: `bridge-000013-telemetry.csv`, `-pose.csv`, `-diagnostics.csv`, `-calibration-report.csv`, `-commands.csv`, `-calibration-set.csv` and `-events.csv`, and the bridge's own `-bridge-link-counts.csv` (`time_s,accepted,rejected`: the bridge decoder's counts since it started), only those with rows. The events file's first row is the bridge log started event, with the boot mode (`wifi_drive` or `setup`) and the time since the bridge's power-up in its `mode` and `uptimeMs` columns. The summary names the bridge as the writer and says whether the file ended cleanly (it reached its size limit, or the bridge restarted on purpose: leaving setup mode, or BOOT held through the logo, unless the card did not finish within 1.5 s, which reads as cut off) or was cut off (the card was pulled or the power cut, the usual end of a bridge file).

The bridge's and the handheld's logs of one session have unrelated clocks; the robot frames' sequence numbers, in both, are what lines them up. [Development](development.md#session-logs) gives the converter's options and output in full.
