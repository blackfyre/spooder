## MODIFIED Requirements

### Requirement: Deterministic build
`mise run assembly-page` SHALL run the renderer tests, export the reference parts' geometry it reads from STEP from their MitCad designs into `build/`, extract the geometry, plan, solve and write `docs/assembly/index.html`. The same sources SHALL write the same page byte for byte. Its dependencies SHALL be pinned: build123d locked inline, Node in `mise.toml`, MitCad through the repository's shared MitCad pin. When a reference part's MitCad design is missing, or the designs' recorded source digests differ from the committed reference scripts, the export SHALL fail naming the part or the script and the command that builds the designs.

#### Scenario: Rebuilding unchanged sources
- **WHEN** `mise run assembly-page` is run twice with no source change
- **THEN** `git status` shows no change to `docs/assembly/`

#### Scenario: Part designs not built
- **WHEN** `mise run assembly-page` is run before the reference parts' designs have been built
- **THEN** it fails naming the missing parts and `mise run cad-reference`, and writes no page

#### Scenario: Part designs stale
- **WHEN** the reference parts' designs were built from scripts other than the committed ones
- **THEN** the export fails naming the reference script whose digest differs and `mise run cad-reference`, and writes no page
