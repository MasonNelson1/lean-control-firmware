"""Export LEAN Claude Code sessions to scrubbed markdown.

Usage: python -X utf8 export_sessions.py <out_dir> [--since YYYY-MM-DD]

Reads every main-thread transcript under ~/.claude-hub/projects/*LEAN-Codebase*/
(the main checkout and the T3 worktrees) plus the subagent transcripts in each
session's subagents/ folder. Writes one markdown file per session with what was
typed, Claude's replies and a one-line note per tool call. Tool output, thinking
and system messages are left out. scrub() removes local paths and email
addresses, plus the names in a private list kept outside the repo (PRIVATE
below). The team (Charles, Mason, Caleb, Brian, Dan) and the rider Parker may
be named; the HC-06 PIN is not a secret.
Prints one tab-separated line per exported file: name, start, words, title.
"""
import json, sys, re, glob, os, pathlib

SR = re.compile(r'<system-reminder>.*?</system-reminder>', re.S)
T3 = re.compile(r'\[T3 Code: the agent in T3 thread "[^"]*" sent this message, not the user\.\]')

HOME = r'(?:[A-Za-z]:[\\/]+|/mnt/c/|/c/)Users[\\/]+(?:CharlesFriley|CHARLE~1)'
S = r'[\\/]+'
SCRUB = [
    (re.compile(HOME + S + r'Projects' + S + r'LEAN-Codebase', re.I), '<repo>'),
    (re.compile(HOME + S + r'Projects' + S + r'LEAN-[\w.-]+', re.I), '<worktree>'),
    (re.compile(HOME + S + r'\.t3' + S + r'worktrees' + S + r'LEAN-Codebase' + S + r't3-[0-9a-f-]+', re.I), '<worktree>'),
    (re.compile(r'(?:' + HOME + r'|~)' + S + r'\.claude-hub' + S + r'projects' + S + r'[^\\/\s`"\')]+' + S + r'memory', re.I), '<claude-memory-dir>'),
    (re.compile(r'(?:' + HOME + r'|~)' + S + r'\.claude-hub' + S + r'projects' + S + r'[^\\/\s`"\')]+', re.I), '<claude-project-dir>'),
    (re.compile(r'C--Users-CharlesFriley[\w-]*', re.I), '<claude-project-dir>'),
    (re.compile(HOME + S + r'OneDrive[^\\/]*', re.I), '~/OneDrive'),
    (re.compile(HOME, re.I), '~'),
    (re.compile(r'/home/charles\b'), '~'),
    (re.compile(r'\bCharlesFriley\b'), 'charles'),
    # email addresses (keep the commit trailer address)
    (re.compile(r'\b(?!noreply@anthropic\.com)[\w.%+-]+@[\w-]+(?:\.[\w-]+)*\.[a-z]{2,}\b', re.I), '<email>'),
]
# Names of people outside the team, the employer and other projects stay out of
# the repo: they live in a local list, one [regex, replacement, flags] per entry.
PRIVATE = os.path.expanduser('~/.claude-hub/lean-export-scrub.json')
if not os.path.exists(PRIVATE):
    sys.exit(f'missing {PRIVATE}: the private name list. Create it before exporting.')
SCRUB[-1:-1] = [(re.compile(r, re.I if 'i' in fl else 0), rep) for r, rep, fl in json.load(open(PRIVATE, encoding='utf-8'))]


def scrub(x):
    x = T3.sub('*(Brief from another Claude thread, not typed by Charles.)*', x)
    for r, s in SCRUB:
        x = r.sub(s, x)
    return x


def tool_line(b):
    raw = b.get('name', '')
    n = raw.split('__')[-1]
    if '__' in raw:
        n = re.sub(r'^[a-z]+_', '', n)
    i = b.get('input', {}) or {}
    d = i.get('description') or i.get('command') or i.get('file_path') or i.get('prompt') or i.get('query') or i.get('skill') or i.get('message') or ''
    d = str(d).strip().splitlines()[0] if str(d).strip() else ''
    return f"> `{n}` {d[:200]}"


def export(f, kind, out):
    title = None; ai_title = None; first = None; branch = None; rows = []
    for l in open(f, encoding='utf-8'):
        try:
            d = json.loads(l)
        except Exception:
            continue
        t = d.get('type')
        if t == 'custom-title':
            title = d.get('customTitle') or d.get('title') or title
        if t == 'ai-title':
            ai_title = d.get('aiTitle') or ai_title
        if t not in ('user', 'assistant') or d.get('isMeta'):
            continue
        first = first or d.get('timestamp'); branch = branch or d.get('gitBranch')
        c = d.get('message', {}).get('content')
        if isinstance(c, str):
            c = [{'type': 'text', 'text': c}]
        parts = []
        for b in c or []:
            bt = b.get('type')
            if bt == 'text':
                x = SR.sub('', b['text']).strip()
                if not x or x.startswith('<command-') or x.startswith('<local-command') or '[SYSTEM NOTIFICATION' in x or x.startswith('<task-notification'):
                    continue
                parts.append(x)
            elif bt == 'tool_use' and t == 'assistant':
                parts.append(tool_line(b))
        if parts:
            rows.append(('**User**' if t == 'user' else '**Claude**', '\n\n'.join(parts)))
    if not any(w != '**Claude**' for w, _ in rows):
        return None
    md = []; prev = None
    for w, x in rows:
        if w != prev:
            md.append(f"\n{w}:\n"); prev = w
        md.append(x + "\n")
    p = pathlib.Path(f)
    if kind == 'agent':
        sid = p.stem.removeprefix('agent-')[:8]
        parent = p.parent.parent.name[:8]
        who = f"Subagent of session `{parent}`"
    else:
        sid = p.stem[:8]
        who = 'Main thread'
    title = scrub(title or ai_title or 'Untitled session')
    name = f"{(first or '')[:10]}-{kind}-{sid}.md"
    head = f"# {title}\n\nClaude Code session `{sid}`, started {first}, branch `{branch}`. {who}. Tool calls are shown as one-liners; tool output, thinking and system messages are left out.\n"
    text = scrub(head + ''.join(md))
    (out / name).write_text(text, encoding='utf-8')
    return name, first, len(text.split()), title


def main():
    out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    since = sys.argv[sys.argv.index('--since') + 1] if '--since' in sys.argv else ''
    files = []
    for p in glob.glob(os.path.expanduser('~/.claude-hub/projects/*LEAN-Codebase*/')):
        files += [(f, 'main') for f in glob.glob(p + '*.jsonl')]
        files += [(f, 'agent') for f in glob.glob(p + '*/subagents/*.jsonl') + glob.glob(p + '*/*/subagents/*.jsonl')]
    n = 0
    for f, k in files:
        r = export(f, k, out)
        if r and r[1] and r[1][:10] >= since:
            n += 1
            print('\t'.join(map(str, r)))
        elif r:
            (out / r[0]).unlink()
    print(len(files), 'files', n, 'exported', file=sys.stderr)


if __name__ == '__main__':
    main()
