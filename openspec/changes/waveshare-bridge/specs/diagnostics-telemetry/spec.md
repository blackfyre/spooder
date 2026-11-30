## MODIFIED Requirements

### Requirement: Diagnostics frame in the link protocol
The diagnostics frame SHALL be an additional frame type of link protocol version 3, without changing the protocol version or any other frame. Golden vectors for it SHALL be part of the protocol's golden frame file, and every implementation SHALL decode and re-encode them byte for byte. A receiver that does not expect diagnostics frames SHALL ignore them.

#### Scenario: Bridge firmware unchanged
- **WHEN** a bridge is connected to a robot that sends diagnostics frames on the bridge link
- **THEN** the bridge counts them as accepted frames, rejects none of them, and drives and shows status as it would without them, in WiFi drive and in setup mode
