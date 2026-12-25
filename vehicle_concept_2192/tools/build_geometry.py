"""在当前 Linux overlay 内生成本机几何算子。不读取设备、不联网。"""
from pathlib import Path
import shutil, subprocess,os
base=Path(__file__).resolve().parents[1]
def main():
    import concept_field
    dest=Path(concept_field.__file__).resolve().parent
    if (base/'install').resolve() not in dest.parents:raise RuntimeError('foreign package '+str(dest))
    so=dest/'libconcept_geometry.so'
    cc=shutil.which('cc') or shutil.which('gcc')
    if not cc:
        if so.exists():raise RuntimeError('remove stale build/install before rebuilding')
        print('No C compiler. Reference NumPy implementation selected.')
        return
    tmp=so.with_suffix('.pending')
    subprocess.run([cc,'-std=c99','-O3','-ffp-contract=off','-fno-math-errno','-Wall','-Wextra','-shared','-fPIC',str(base/'src/concept_field/advance.c'),'-lm','-o',str(tmp)],check=True)
    os.replace(tmp,so)
    from concept_field.fast27 import NATIVE
    if NATIVE is None and os.environ.get('CONCEPT_GEOMETRY')!='numpy':raise RuntimeError('native geometry missing')
    print('Concept geometry built locally',so)
if __name__=='__main__':main()
