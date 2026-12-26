"""Flag unfinished items. This helper does not inspect screenshots or verify contributions."""
from pathlib import Path
import sys
ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'src/grup12_final'
sys.path.insert(0, str(SRC))
from grup12_final.validation import validate_map

problems=[]
try:
    validate_map(SRC / 'maps/campus.yaml')
except Exception as e:
    problems.append(str(e))
for kind in ('wrong','goals'):
    logs=sorted((ROOT / 'evidence').glob('*_'+kind+'.csv'))
    if not logs:
        problems.append('Ölçüm eksik — '+kind)
        continue
    data=logs[-1].read_text()
    expected = ['end'] if kind=='wrong' else ['goal_1_success','goal_2_success','goal_3_success']
    if not all(','+item+',' in data for item in expected):
        problems.append('Son kayıt tamamlanmamış — '+logs[-1].name)
for item in ['mapping','mapped','saved','tf','amcl','wrong','after','goal1','goal2','goal3','box','detour']:
    if not any((ROOT / 'evidence' / (item+ext)).is_file() for ext in ['.png','.jpg','.jpeg']):
        problems.append(f'Görüntü bulunamadı — evidence/{item}.png')
for line in problems:
    print('•',line)
if not problems:
    print('Dosya adları ve temel kayıtlar mevcut. Görsel içerik ve raporu ayrıca inceleyin.')
print('Elle kontrol edin — GitHub bağlantısı ve kişisel commitler, katkı tablosu, PDF, yedek video, canlı prova.')
sys.exit(1 if problems else 0)
