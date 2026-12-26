"""Append actual photos in pairs without changing the original editable draft."""
from datetime import datetime
from pathlib import Path
import sys
try:
    from docx import Document
    from docx.shared import Inches
    from docx.enum.text import WD_ALIGN_PARAGRAPH
except ImportError:
    sys.exit('Belge aracı için Ubuntu terminalinde sudo apt-get install python3-docx çalıştırın.')

ROOT = Path(__file__).resolve().parents[1]
PAIRS = [
    ('Mapping', [('mapping','SLAM in progress'),('mapped','Map at the end of the survey')]),
    ('Saved map and transforms', [('saved','Reloaded map or saved occupancy grid'),('tf','Live TF tree from rqt_tf_tree')]),
    ('Localization', [('amcl','Particle cloud after map reload'), ('wrong','Initialization with an incorrect pose')]),
    ('Pose test and obstacle', [('after','Estimate after the motion test'), ('box','New obstacle in Gazebo')]),
    ('First navigation leg', [('detour','Paths and costmaps while approaching the crate'), ('goal1','First goal observation')]),
    ('Remaining navigation legs', [('goal2','Second goal observation'), ('goal3','Third goal observation')]),
]


def append_pictures():
    pics={}
    for _,pair in PAIRS:
        for key,_ in pair:
            for suffix in ('.png','.jpg','.jpeg'):
                file=ROOT/'evidence'/(key+suffix)
                if file.is_file():
                    pics[key]=file
                    break
    if not pics:
        sys.exit('Henüz görüntü yok. Dosya adları için evidence/README.md dosyasına bakın.')
    doc=Document(ROOT/'docs/Grup12_Rapor_Taslak.docx')
    idx=3
    for heading,pair in PAIRS:
        if not any(key in pics for key,_ in pair):
            continue
        h=doc.add_heading(heading,1)
        h.paragraph_format.page_break_before=True
        for key,title in pair:
            if key not in pics:
                print('Eksik ekran görüntüsü:',key)
                continue
            p=doc.add_paragraph()
            p.alignment=WD_ALIGN_PARAGRAPH.CENTER
            p.paragraph_format.keep_with_next=True
            drawing=p.add_run().add_picture(str(pics[key]))
            k=min(Inches(6.3)/drawing.width,Inches(3.33)/drawing.height)
            drawing.width, drawing.height=int(drawing.width*k),int(drawing.height*k)
            doc.add_paragraph(f'Figure {idx}. {title}.','Caption')
            idx+=1
    out=ROOT/'docs'/datetime.now().strftime('Rapor_Gorselli_Taslak_%Y%m%d_%H%M%S.docx')
    doc.save(out)
    print(out)
    print(len(pics),'görüntü eklendi. Sarı alanları ve görselleri kontrol edip belgeyi düzenleyin.')


if __name__=='__main__':
    append_pictures()
