## Purpose

The whole robot's CAD structure under VeryADR ADR 0148: a recorded reference graph, one top parameter source and scaffold models in one MitCad design, so that every value two models share is defined once and flows one way to the part models.

## ADDED Requirements

### Requirement: Recorded reference graph
The robot's CAD folder SHALL carry a README with a Mermaid diagram of the design's reference graph. The diagram SHALL show every parameter source, scaffold model, library input, part model and assembly, and the references between them. The README SHALL state each reference the diagram draws as one sentence, and SHALL state that a missing connection means no reference. Part models and the assembly that later changes will add SHALL appear as planned nodes, marked as planned. A change that adds, removes or redirects a reference SHALL update the diagram in the same change.

#### Scenario: A reference is added
- **WHEN** a script gains a reference from one node of the graph to another
- **THEN** the same change updates the diagram and its sentences, and a review that finds the diagram out of date answers the change with a finding

#### Scenario: Reading a reference
- **WHEN** the reader looks for where a node's values come from
- **THEN** the diagram shows the nodes above it, and the sentences below it name each reference

### Requirement: One top parameter source
Every value that more than one model of the robot uses SHALL be a named parameter in the top parameter source, a committed MitCad script of `add_parameter` commands only. Each parameter SHALL be in a named group, carry a unit and carry a comment that states where its value comes from: a measurement with its method, a library part's datasheet or model, or a design choice. The groups SHALL include at least the robot's leg geometry (`robot`), Frame Top's interface to the electronics mount (`frame_interface`), the shared fastener and fit values (`fasteners`), and one group per library part whose dimensions position or size other parts. A value that only one model uses SHALL NOT be in the top parameter source. The build SHALL fail, naming the script and the command, when the parameter source holds a command other than `add_parameter`, or a parameter without a group, a unit or a comment.

#### Scenario: A shared value is tuned
- **WHEN** a fastener parameter, such as the M3 heat-set insert's mouth diameter, is changed in the top parameter source and the build is run
- **THEN** every scaffold model that uses it rebuilds with the new value

#### Scenario: A stray command
- **WHEN** the top parameter source holds a command that is not `add_parameter`, or a parameter without a comment
- **THEN** the build fails naming the script and the command, before MitCad runs it

### Requirement: Scaffold models without production parts
The scaffold models SHALL hold only the geometry that two or more models below them need: named rough solids that claim space, interface faces, datums and shared hole patterns. They SHALL hold no production part. Every body SHALL be named. Every sketch SHALL be fully constrained, every dimension SHALL be driven by an expression of the parameter source's parameters, and every sketch and feature SHALL be placed on the parameter-driven geometry, not on fixed planes or points written as numbers. The scaffold SHALL include at least:
- the body frame;
- Frame Top's interface to the electronics mount;
- the six leg pivots;
- a leg scaffold with the coxa, femur and knee axes, the foot tip and the MG996R servo envelope;
- an electronics scaffold with the envelopes of the boards and connectors the mount holds.
A scaffold model SHALL reference only the parameter source and the models above it in the graph.

#### Scenario: A parameter moves the scaffold
- **WHEN** a `robot` parameter, such as the femur's axis-to-axis length, is changed and the build is run
- **THEN** the leg scaffold's knee axis and foot tip move with it, and nothing in the scaffold is left at the old value

#### Scenario: An unnamed or loose sketch
- **WHEN** a scaffold body has no name, or a scaffold sketch has degrees of freedom left
- **THEN** the build fails naming the design, the body or the sketch

#### Scenario: A reference that points up
- **WHEN** a scaffold model references a model below it or beside it in the graph
- **THEN** the build fails naming the two models

### Requirement: One design, built with the pinned MitCad
`mise run cad-robot` SHALL replay the top parameter source and then the scaffold script, with the MitCad that `tools/mitcad.sh` pins, into one design at `build/cad/spooder.mitcad`. It SHALL write only under `build/cad/`, except `robot-dimensions.json` (capability `robot-dimensions`), and SHALL commit nothing. The robot's parameter source, scaffold models, and the part models and assembly that later changes add SHALL stay in this one design until the user declares design freeze. The build SHALL fail when the pinned MitCad is missing or reports another version, or when any feature fails to build.

#### Scenario: A clean build
- **WHEN** `mise run cad-robot` runs on a clean checkout
- **THEN** it writes `build/cad/spooder.mitcad`, every check passes and `git status` shows no change

#### Scenario: The wrong MitCad
- **WHEN** the MitCad found reports a version other than the pinned one
- **THEN** the build fails before it runs any script, naming both versions

### Requirement: Agreement with the drafts
Until the part models are rebuilt on the scaffold, the build SHALL check that every interface value the parameter source and the scaffold define agrees with the drafts within 10⁻³ mm: the mount frames and hole patterns of the reference parts' group designs, and the electronics mount's parameters that hold the same value. Each check SHALL name the parameter or scaffold feature and the draft's value it is compared with. The build SHALL fail, naming both values, on any disagreement. A value the drafts hold differently from each other SHALL be reported with all its copies and SHALL fail the build until the user decides which copy is right.

#### Scenario: The mount's copy drifts
- **WHEN** `FRAME_FLOOR_INSERT_X` in `mount.json` differs from the `frame_interface` parameter by more than 10⁻³ mm
- **THEN** the build fails naming both values and the two sources

#### Scenario: Two drafts disagree
- **WHEN** two drafts hold different values for the same interface, such as a hole pair's spacing on the frame and on the part that screws to it
- **THEN** the build fails listing every copy and its value, and the change surfaces the conflict to the user
