import json,sys,re,glob,os,pathlib
out=pathlib.Path(sys.argv[1]); out.mkdir(parents=True,exist_ok=True)
SR=re.compile(r'<system-reminder>.*?</system-reminder>',re.S)
def tool_line(b):
    n=b.get('name','').split('__')[-1]; i=b.get('input',{}) or {}
    n=re.sub(r'^[a-z]+_','',n) if '__' in b.get('name','') else n
    d=i.get('description') or i.get('command') or i.get('file_path') or i.get('prompt') or i.get('query') or i.get('skill') or i.get('message') or ''
    d=str(d).strip().splitlines()[0] if str(d).strip() else ''
    return f"> `{n}` {d[:200]}"
def export(f,kind):
    title=None; first=None; branch=None; rows=[]
    for l in open(f,encoding='utf-8'):
        try:d=json.loads(l)
        except:continue
        t=d.get('type')
        if t=='custom-title': title=d.get('customTitle') or d.get('title') or title
        if t not in('user','assistant'):continue
        if d.get('isMeta'):continue
        first=first or d.get('timestamp'); branch=branch or d.get('gitBranch')
        m=d.get('message',{}); c=m.get('content')
        if isinstance(c,str): c=[{'type':'text','text':c}]
        parts=[]
        for b in c or []:
            bt=b.get('type')
            if bt=='text':
                x=SR.sub('',b['text']).strip()
                if not x or x.startswith('<command-') or x.startswith('<local-command') or '[SYSTEM NOTIFICATION' in x or x.startswith('<task-notification'):continue
                parts.append(x)
            elif bt=='tool_use' and t=='assistant':
                parts.append(tool_line(b))
        if not parts:continue
        who='**User**' if t=='user' else '**Claude**'
        rows.append((who,'\n\n'.join(parts)))
    if not any(w!='**Claude**' for w,_ in rows):return None
    # merge consecutive same-speaker
    md=[]; prev=None
    for w,x in rows:
        if w!=prev: md.append(f"\n{w}:\n"); prev=w
        md.append(x+"\n")
    date=(first or '')[:10]; sid=pathlib.Path(f).stem[:8]
    name=f"{date}-{kind}-{sid}.md"
    head=f"# {title or 'Untitled session'}\n\nClaude Code session `{sid}`, started {first}, branch `{branch}`. {'Subagent' if kind!='main' else 'Main thread'}. Tool calls are shown as one-liners; tool output, thinking and system messages are left out.\n"
    (out/name).write_text(head+''.join(md),encoding='utf-8'); return name
files=[]
for p in glob.glob(os.path.expanduser('~/.claude-hub/projects/*LEAN-Codebase*/')):
    for f in glob.glob(p+'*.jsonl'): files.append((f,'main'))
    for f in glob.glob(p+'*/subagents/*.jsonl')+glob.glob(p+'*/*/subagents/*.jsonl'): files.append((f,'agent'))
n=0
for f,k in files:
    r=export(f,k); n+=bool(r)
print(len(files),'files',n,'exported')
