# Global conventions

## Pull requests

- Write everything that ends up on a PR in English, in every repository. This
  applies regardless of the language used in the conversation or in the
  repository's own documents. It covers:
  - PR titles and descriptions (body)
  - review bodies and inline review comments
  - replies on review threads, and PR issue comments
- Replies to the user in the conversation stay in the user's language; only the
  text posted to GitHub is English.
- Never post to a PR without the user's explicit approval for that post. This
  covers reviews, inline comments, thread replies and issue comments. After a
  review, present the findings first (in any language, e.g. the English draft
  itself), and post only after the user approves. Approval of one post doesn't
  carry over to the next review.
- In code reviews, post findings as inline comments on the lines they concern
  whenever possible, so each can be answered and resolved on its own. Keep the
  review body for what has no single line: the scope read, tests run, the
  overall verdict, and findings that span files or concern deleted files.
- On a re-review, resolve your own review threads whose fix you verified against
  the code or a test. This is part of the re-review and needs no separate
  approval. Leave open the threads whose fix is not confirmed, and new nits.
  Report which threads were resolved.
- Always self-review the diff before creating a PR. Read the full diff against
  the base branch, check for unintended changes (unrelated files, lock churn,
  debug leftovers), confirm that docs/comments that reference the changed
  behavior are still accurate, and fix any issues before opening the PR.
- You may launch one subagent per PR, both for opening PRs and for reviewing
  them, without asking first. With several PRs, give each its own subagent and
  run them in parallel.
  - When opening PRs, run each subagent in its own git worktree so that branches
    don't collide.
  - When reviewing, the subagent returns its findings and posts nothing; the
    main session presents them and posts after the user approves.
  - The falsifier subagent in the code review rules is separate and doesn't
    count toward this limit.

@~/.claude/code-review.md
