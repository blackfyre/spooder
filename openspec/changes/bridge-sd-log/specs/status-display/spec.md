## ADDED Requirements

### Requirement: SD log shown
The bridge screen SHALL show the state of its microSD log (see the `bridge-sd-log` capability):
- every page's header SHALL carry a recording mark, a dot, while a log file is being written, and nothing in its place otherwise; the header has no room for a word beside its widest texts, so the recording is named in words by the link page's log line;
- the link page SHALL show one log line, in words: the log as absent (no card) in the muted tone; while recording, the file's session number and its size in the good tone; and in the warning tone, a full card, a card error, the card's names used up, or, while recording, the number of records dropped since the file started when it is above zero;
- the setup screen, which has no header or link page, SHALL show the same log line, with the same words and tones, beside the setup text.

The SD log's state SHALL NOT appear in the status strip, and SHALL NOT take the place of any other field. With no card in the slot, nothing on any page SHALL be shown in the warning or fault tone because of the log.

#### Scenario: No card
- **WHEN** the TF slot is empty
- **THEN** no page shows a recording mark, the link page shows the log as absent in the muted tone, and the status strip shows what it would show without logging

#### Scenario: Recording
- **WHEN** the bridge writes log file 13 and it has reached 2.4 MiB with no record dropped
- **THEN** every page's header shows the recording mark, and the link page shows file 13 and 2.4 MiB in the good tone

#### Scenario: Full card
- **WHEN** logging has stopped because the card is full
- **THEN** no page shows the recording mark, the link page shows the card as full in the warning tone, and the status strip is unchanged

#### Scenario: Records dropped
- **WHEN** the bridge writes a file in which 25 records have been dropped
- **THEN** the header shows the recording mark, and the link page shows the 25 dropped records in the warning tone

#### Scenario: Card error
- **WHEN** logging has stopped because of a card error
- **THEN** no page shows the recording mark, the link page shows the card error in the warning tone, and the status strip is unchanged

#### Scenario: Names used up
- **WHEN** the card's log folder holds `bridge-999999.splog`
- **THEN** no page shows the recording mark, the link page shows that the card's names are used up in the warning tone, and the status strip is unchanged

#### Scenario: Setup mode
- **WHEN** the bridge is in setup mode, in any state of the log (no card, recording, recording with records dropped, full card, card error, names used up)
- **THEN** the setup screen shows, beside the setup text, the log line the link page would show in that state, in the same words and tone, with the QR code and the setup text shown as without logging
