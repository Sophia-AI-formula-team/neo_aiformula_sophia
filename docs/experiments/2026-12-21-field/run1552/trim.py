from common import *
import pickle
for d in p:
 d['tracking']={k:v for k,v in (d.get('tracking')or{}).items()if k in ('observed_road','phase_cap','reason_counts','margin_m','smooth','avoid','phase_cap')}
for d in l[:-1]:
 for k in list(d):
  if type(d[k]) is list:del d[k]
pickle.dump((g,p,s,o,a,l,ranges),open('quick','wb'))
