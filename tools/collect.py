"""Create a local archive for reviewing the run. No network access."""
from pathlib import Path
from datetime import datetime
from zipfile import ZipFile,ZIP_DEFLATED
ROOT = Path(__file__).resolve().parents[1]
e = ROOT/'evidence'
files=list(e.glob('*.csv')) + list(e.glob('session_*/*.log'))
for stem in 'mapping mapped saved tf amcl wrong after goal1 goal2 goal3 box detour'.split():
    for ext in ('.png','.jpg','.jpeg'):
        files.append(e/(stem+ext))
for ext in ('.pgm','.yaml'):
    files.append(ROOT/'src/grup12_final/maps'/('campus'+ext))
files = [p for p in files if p.is_file() and not p.is_symlink() and ROOT in p.resolve().parents]
if not files:
    raise SystemExit('Henüz toplanacak deney verisi yok.')
out = ROOT/datetime.now().strftime('Grup12_Deney_%Y%m%d_%H%M%S.zip')
with ZipFile(out,'x',ZIP_DEFLATED) as z:
    for p in files:
        z.write(p,p.relative_to(ROOT))
print(f'{out.name} hazır. {len(files)} dosya eklendi. Paylaşmadan önce görüntü ve günlükleri kontrol edin.')
