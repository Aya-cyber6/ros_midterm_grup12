"""Interactive two-stage rehearsal. Manage only the launch processes started here."""
import contextlib
import datetime
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
LOG = ROOT / 'evidence' / datetime.datetime.now().strftime('session_%Y%m%d_%H%M%S')
LOG.mkdir(parents=True,exist_ok=True)


def run(name, allow=()):
    print(f'→ bash run.sh {name}',flush=True)
    p = subprocess.run(['bash','run.sh',name], cwd=ROOT)
    if p.returncode and p.returncode not in allow:
        raise RuntimeError(f'{name} adımı başarısız (kod {p.returncode}).')
    return p.returncode


@contextlib.contextmanager
def session(mode):
    log = LOG / (mode+'.log')
    print(f'Gazebo ve RViz açılıyor. Günlük: {log}',flush=True)
    with log.open('w') as f:
        p = subprocess.Popen(['bash','run.sh',mode],cwd=ROOT,stdout=f,stderr=subprocess.STDOUT,
                             start_new_session=True)
        try:
            time.sleep(3)
            if p.poll() is not None:
                raise RuntimeError(log.read_text(errors='replace')[-1400:])
            yield
        finally:
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
                try:
                    p.wait(timeout=22)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid,signal.SIGTERM)
                    p.wait(timeout=10)
            time.sleep(3)


def prompt(msg):
    if input(msg+'  [Enter: devam, q: çık] ').strip().lower()=='q':
        raise KeyboardInterrupt


def main():
    print('Yalnızca simülasyon içindir. Başka bir grup12 oturumu açık olmamalı.')
    prompt('Ekran kaydını başlatın. Haritalama turu otomatik sürülecek.')
    with session('map'):
        print('Harita oluşurken RViz görüntüsünü alın.',flush=True)
        if run("tour", allow=(1,)):
            if input("Tur durdu. Harita tamamsa tamam yazin: ") != "tamam":
                raise KeyboardInterrupt
        prompt('Haritayı inceleyin ve son görüntüyü alın. Eksikse kaydetmeden çıkın.')
        run('save')
    with session('nav'):
        run('check')
        prompt('Kayıtlı haritayı ve AMCL konumunu görüntüleyin. Şimdi yanlış tahmin verilecek.')
        code = run('wrong',allow=(3,))
        if code:
            prompt('Tahmin yeterince düzelmedi. Hata kaydını koruyun. Başlangıçta elle sıfırlama uygulansın mı?')
            run('reset')
        prompt('AMCL ve tarama örtüşmesini kontrol edin. Şimdi kırmızı kutu eklenecek.')
        run('box')
        prompt('Kutuyu görüntüleyin. Üç hedef boyunca ekran kaydını sürdürün.')
        run('goals')
        run('summary')
        prompt('Diğer terminalde bash run.sh tf ile TF görüntüsünü alın. Enter simülasyonu kapatır.')
    print('Kaydı bitirin. Harita, günlükler, görüntüler ve rapor için README dosyasına bakın.')


if __name__ == '__main__':
    try:
        main()
    except (EOFError, KeyboardInterrupt):
        sys.exit('Prova durduruldu.')
    except (RuntimeError, subprocess.SubprocessError) as error:
        sys.exit(f'{error}\nGünlükler: {LOG}')
