"""Summarise phases from real logs only. A route status does not certify collision avoidance."""
from pathlib import Path
import csv
import sys
import math

DATA = Path(__file__).resolve().parents[1] / 'evidence'


def rows_for(p):
    with p.open(newline='') as f:
        return list(csv.DictReader(f))


def summary(p):
    data = rows_for(p)
    print(p.name)
    if not data:
        print('  Ölçüm yok.')
        return
    if p.name.endswith('_goals.csv'):
        successes = sorted({r['phase'] for r in data if r['phase'].endswith('_success')})
        print('  Nav2 başarı kayıtları', ', '.join(successes) or 'yok')
        leg = [r for r in data if r['phase']=='goal_1']
        if leg:
            gap = min(float(r['gap_to_planned_box_m']) for r in leg)
            print(f'  Planlanan kutu ile 0,36 m disk arasındaki en küçük örneklenmiş pay {gap:.3f} m.')
            print('  Kutu varlığını, hareketi ve teması ayrıca videodan doğrulayın.')
        print('  Global plan, yerel plan, global ve yerel maliyet haritası mesaj sayıları',
              *(data[-1][key] for key in ('global_paths','local_paths','global_costmaps','local_costmaps')))
    else:
        last = data[-1]
        if last['phase']!='end' or not last['position_error_m']:
            print('  Tamamlanmış ölçüm yok.')
            return
        print(f"  Son konum hatası {float(last['position_error_m']):.3f} m. "
              f"Yön hatası {math.degrees(float(last['heading_error_rad'])):.1f} derece.")
        print(f"  Ölçüm zamanları, AMCL {float(last['amcl_stamp']):.2f} s ve Gazebo {float(last['truth_stamp']):.2f} s.")


if __name__=='__main__':
    logs = [Path(x) for x in sys.argv[1:]]
    if not logs:
        for kind in ['wrong','reset','goals']:
            logs.extend(sorted(DATA.glob(f'*_{kind}.csv'))[-1:])
        print('Her deney türünün en son kaydı listelenir. Farklı oturumların tarihlerini kontrol edin.')
    for p in logs:
        summary(p)
    if not logs:
        print('Henüz deney kaydı yok.')
