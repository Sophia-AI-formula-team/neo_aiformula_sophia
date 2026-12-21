"""现场桌面入口。只有实时面板，默认输出关闭。"""
import json,os,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'src/concept_control_gate'))
from concept_control_gate.session import Settings
from dataclasses import replace

def current(path):
    try:
        saved=Settings(**json.loads(path.read_text('utf8')))
        return replace(saved,controller='direct')
    except (OSError,TypeError,ValueError):
        return Settings('direct',2.,3.5,0.,0.,measure_only=True)

def main():
    if len(sys.argv)!=1 or not (os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY')):
        raise SystemExit('从车机桌面打开 Concept')
    state=ROOT/'field-runs'
    cfg=current(state/'session219.json')
    os.chdir(ROOT)
    os.environ.update(FIELD_SETTINGS=cfg.encode(),CONCEPT_CONTROLLER='direct',
                      CONCEPT_VISION='D19R',CONCEPT_MODE='vehicle',CONCEPT_LAUNCH_UI='1',
                      CONCEPT_FIELD_HOME=str(state))
    os.execvp('bash',['bash','field','live','C','%.2f'%cfg.flying])
if __name__=='__main__':main()
