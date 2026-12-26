"""Save into a temporary directory, check, keep a backup and use a relative image name."""
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
import shutil
import subprocess
import sys
import yaml

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / 'src/grup12_final'
sys.path.insert(0, str(PKG))
from grup12_final.validation import validate_map


def save():
    maps = PKG / 'maps'
    maps.mkdir(exist_ok=True)
    with TemporaryDirectory(dir=maps) as tmp:
        dest = Path(tmp) / 'campus'
        subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(dest),
                        '--fmt', 'pgm', '--ros-args', '-p', 'use_sim_time:=true',
                        '-p', 'save_map_timeout:=20.0'], check=True, timeout=70)
        filename = dest.with_suffix('.yaml')
        m = yaml.safe_load(filename.read_text())
        m['image'] = 'campus.pgm'
        filename.write_text(yaml.safe_dump(m, sort_keys=False))
        validate_map(filename)
        backup = ROOT / 'evidence' / datetime.now().strftime('prior_map_%Y%m%d_%H%M%S_%f')
        for ext in ('.pgm', '.yaml'):
            old = maps / ('campus' + ext)
            if old.exists():
                backup.mkdir(exist_ok=True, parents=True)
                shutil.copy2(old, backup / old.name)
        for ext in ('.pgm', '.yaml'):
            dest.with_suffix(ext).replace(maps / ('campus'+ext))
        print('SLAM haritası kaydedildi:', maps / 'campus.yaml')


if __name__ == '__main__':
    save()
