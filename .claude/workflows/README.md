# Workflows

## deliver-changes

`deliver-changes.js` takes briefs, existing OpenSpec change names or approvals (`args: {items: [...], push?: true}`) and runs each change, unattended and in parallel, in its own delivery worktree (`mise run worktree-add`):
- propose the change, and review the proposal (the code-review skill; Codex is no longer available);
- apply it task group by task group, with a review of each group;
- run the touched areas' gates, a final review against the spec, and a security review where input arrives from outside;
- update the docs and archive the change (only with no task open; hardware tasks keep it unarchived);
- resume an existing change in its delivery worktree with a `{resume: "<change>", base: "<start commit>"}` item (the proposal review is skipped: it was already done);
- merge, one change at a time: rebase, re-run the gates, fast-forward `main` and push. A high-risk change (`tools/risk-tier.sh`) stops before the merge until its exact commit is approved with a `{merge: "<name>", approve: "<commit>"}` item.

Every review follows `REVIEW.md`. A blocked or waiting change keeps its worktree for inspection. Merges need `main` checked out in the primary checkout, and refuse to touch its uncommitted work. Each change costs about six agents plus one per task group; only one works on a change at a time.
