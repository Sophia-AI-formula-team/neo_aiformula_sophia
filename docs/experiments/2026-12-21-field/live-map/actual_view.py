from pathlib import Path
import time,json
from concept_field.panel import LapView,W
p=Path(__file__).parent
app=W.QApplication([])
w=LapView();w.resize(720,640);w.data=json.loads((p/'actual.json').read_text());w.updated=time.monotonic()
assert w.grab().save(str(p/'actual.png'))
