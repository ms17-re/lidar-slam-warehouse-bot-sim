"""Development-only gate before demonstrations; never part of a deployed policy."""
import json
import sys
from pathlib import Path
root=Path(sys.argv[1])
rows=json.loads((root/'campaign_results.json').read_text())
by={r['policy']:r for r in rows}
for policy in ('teacher','nearest'):
    row=by.get(policy,{})
    if not (row.get('valid') and row.get('threshold_reached') and row.get('collision_episodes')==0):
        raise SystemExit(f'Development gate failed for {policy}: inspect {root}')
print('Both classical policies passed the development gate.')
