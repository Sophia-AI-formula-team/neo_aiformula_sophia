import json,glob,gzip
with gzip.open('input.jsonl.gz','wt') as out:
 for row in open(glob.glob('../fixmap/*133408*jsonl')[0]):
  t,k,d=json.loads(row)
  if k=='state':out.write(row)
  if k=='plan':
   a=(d.get('tracking') or {}).get('observed_road') or {}
   out.write(json.dumps([t,k,[d['capture_ns'],d['observed'],d['reason'],a]],separators=(',',':'))+'\n')
