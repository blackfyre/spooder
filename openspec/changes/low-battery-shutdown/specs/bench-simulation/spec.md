# Spec Delta

## ADDED Requirements

### Requirement: Battery in bench simulation
In bench simulation, battery protection SHALL judge the measured battery voltage, not a modelled one, by the same rules as in live mode: a pack connected while servo power is switched off is judged as in live mode, and with no pack connected the check is idle. A low-battery fault in simulation SHALL put the modelled body to sleep, as any Sleep-forcing fault does, and SHALL NOT end simulation.

#### Scenario: Simulation on USB alone
- **WHEN** the robot is in bench simulation with no pack connected
- **THEN** the battery state reads no battery, and no battery warning or fault occurs

#### Scenario: Flat pack during simulation
- **WHEN** the robot is in bench simulation with a pack connected whose averaged voltage stays below the shutdown voltage for the debounce time
- **THEN** the low-battery fault latches, the modelled body sleeps, and the robot stays in simulation with no real servo output
