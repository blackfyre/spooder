## MODIFIED Requirements

### Requirement: Diagnostics frame in the link protocol
The diagnostics frame SHALL be a frame type of link protocol version 5, with the layout it has had since version 3. Golden vectors for it SHALL be part of the protocol's golden frame file, and every implementation SHALL decode and re-encode them byte for byte. A receiver that does not expect diagnostics frames SHALL ignore them.

#### Scenario: Bridge firmware unchanged
- **WHEN** a bridge of version 5 is connected to a robot that sends diagnostics frames on the bridge link
- **THEN** the bridge counts them as accepted frames and rejects none of them. In WiFi drive and in setup mode, it drives and shows status as it would without them, and in WiFi drive it relays them.
