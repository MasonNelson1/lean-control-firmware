---
name: lean-high-trust-agents
description: "On LEAN dev branches, give coding subagents high trust; do what they judge right, dial back only if problems show"
metadata:
  node_type: memory
  type: feedback
  originSessionId: aeb9fa31-d8f2-4e83-b6e2-58de0898830f
  modified: 2026-11-22T03:32:07.032Z
---

On the LEAN wheelchair dev branches, use high trust with AI coding agents. Whatever the agent judges right is right; don't constrain them to minimal diffs. Dial back if problems show up (Charles, 2026-11-21, reversing an earlier "keep changes minimal" rule; the CLAUDE.md line was removed).

**Why:** the work is on a separate branch, so nothing breaks the main code; heavy constraints were holding back quality.
**How to apply:** brief subagents to fix what they think is right, including bigger rewrites. Still ask before uploading code that commands a motor. Supersedes the "minimal" guidance in [[lean-team-expertise]]; tuned constants with recorded reasons ([[lean-hardcoded-numbers-deliberate]]) still need a stated reason to change.
