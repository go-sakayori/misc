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

@~/.claude/code-review.md
