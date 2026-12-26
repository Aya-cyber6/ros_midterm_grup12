"""Check a map pair before handing it to Nav2."""
from pathlib import Path
import math
import yaml


def validate_map(path):
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f'{path} eksik. SLAM açıkken bash run.sh save çalıştırın.')
    meta = yaml.safe_load(path.read_text())
    if not isinstance(meta, dict) or not meta.get('image'):
        raise ValueError('Harita YAML dosyasında image eksik.')
    image = path.parent / meta['image']
    if not image.is_file() or image.stat().st_size < 128:
        raise ValueError(f'Harita görüntüsü okunamıyor: {image}')
    if image.suffix.lower() == '.pgm':
        with image.open('rb') as fp:
            if fp.read(2) not in (b'P5', b'P2'):
                raise ValueError('PGM dosyası geçersiz.')
    if (not 0 < float(meta['resolution']) <= 1 or len(meta['origin']) != 3
            or not all(math.isfinite(float(v)) for v in meta['origin'])
            or not 0 <= float(meta['free_thresh']) < float(meta['occupied_thresh']) <= 1):
        raise ValueError('Haritanın eşik, çözünürlük veya orijin ayarları geçersiz.')
    return image
