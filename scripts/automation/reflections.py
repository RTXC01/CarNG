"""Pair matched grazing-light crops from transfer_render.py --reflections."""
from pathlib import Path
from PIL import Image, ImageChops, ImageDraw, ImageEnhance

root=Path(__file__).resolve().parents[2]
work=root/'builds/transfer'


def compare():
    assert (work/'reflections.log').read_text().splitlines()==[
        f'strip_{i}_{flag}' for i in range(3) for flag in (1,0)]+['OK']
    out=Image.new('RGB',(1260,838),'#10161d')
    draw=ImageDraw.Draw(out)
    for col,title in enumerate(['OUTPUT REFLECTION ON','OUTPUT REFLECTION OFF','ABSOLUTE DIFFERENCE x 3']):
        draw.text((25+col*420,15),title,fill='#a8ede7')
    for row,height in enumerate([-320,-190,-60]):
        a,b=[Image.open(work/f'strip_{row}_{flag}.png').convert('RGB').crop((80,116,430,330))
             for flag in (1,0)]
        diff=ImageChops.difference(a,b)
        assert diff.getbbox()
        print(height,diff.getextrema())
        for col,im in enumerate((a,b,ImageEnhance.Brightness(diff).enhance(3))):
            out.paste(im.resize((405,248)),(10+col*420,36+row*266))
        draw.text((398,264+row*266),f'{height} mm',anchor='ra',fill='#ffffff')
    out.save(work/'transfer_reflections.png')


if __name__=='__main__': compare()
