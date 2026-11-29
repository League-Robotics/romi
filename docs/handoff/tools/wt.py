"""Controller helper. usage: wt.py merge TID [test cmd...] | wt.py cleanup TID | wt.py create TID..."""
import sys, datetime, subprocess
from pathlib import Path
import clasi.worktree as w
root=Path('/Users/eric/proj/robot-projects/romi'); sd=root/'clasi/sprints/001-simulated-robot-end-to-end'
SB='sprint/001-simulated-robot-end-to-end'
now=lambda: datetime.datetime.now(datetime.timezone.utc).isoformat()
def rec(tid): return next(r for r in w.read_audit_record(sd)['worktrees'] if r['ticket_id']==tid)
cmd=sys.argv[1]
if cmd=='create':
    print(w.reconcile_worktrees(root, sd))
    for tid in sys.argv[2:]:
        f=next((sd/'tickets').glob(tid+'-*.md')); slug=f.stem[4:][:40].strip('-')
        p=w.create_worktree(root,'001',tid); b=w.create_ticket_branch(p,'001',tid,slug)
        w.write_audit_record(sd,{'ticket_id':tid,'state':'in_progress','path':str(p),'branch':b,'created_at':now()})
        print(tid,p,b)
elif cmd=='merge':
    tid=sys.argv[2]; r=rec(tid); p=Path(r['path'])
    tp=next((p/'clasi/sprints/001-simulated-robot-end-to-end/tickets').glob(tid+'-*.md'))
    ok=w.validate_worktree(p,tp,sys.argv[3:] or ['true'])
    print('validate',ok)
    if not ok:
        print(subprocess.run(['git','status','--porcelain'],cwd=p,capture_output=True,text=True).stdout); sys.exit(1)
    try:
        w.merge_ticket_branch(root,SB,r['branch'])
    except w.MergeConflictError as e:
        w.write_audit_record(sd,{'ticket_id':tid,'state':'conflict','error':str(e)}); print('CONFLICT',e); sys.exit(2)
    w.write_audit_record(sd,{'ticket_id':tid,'state':'merged','merged_at':now()}); print('merged',r['branch'])
elif cmd=='cleanup':
    tid=sys.argv[2]; r=rec(tid)
    w.cleanup_worktree(root,Path(r['path']),r['branch'],keep_branch=False)
    w.write_audit_record(sd,{'ticket_id':tid,'state':'cleaned_up'}); print('cleaned',tid)
