"""身ぶりの動く絵を ../come.gif に書き出す。uv run --no-project --with pillow python anim.py（node と Chrome が要る）"""
import json, subprocess, tempfile
from pathlib import Path
from PIL import Image
here = Path(__file__).resolve().parent
CHROME = r'C:\Program Files\Google\Chrome\Application\chrome.exe'
with tempfile.TemporaryDirectory() as d:
    d = Path(d)
    subprocess.run(['node', str(here / 'anim.mjs'), str(d)], check=True)
    for s in json.loads((d / 'sheets.json').read_text()):
        png = d / f"{s['name']}.png"
        subprocess.run([CHROME, '--headless=new', '--disable-gpu', '--hide-scrollbars', f"--window-size={s['cols'] * s['w']},{s['rows'] * s['h']}",
                        f'--screenshot={png}', (d / f"{s['name']}.svg").as_uri()], check=True, capture_output=True, timeout=60)
        im = Image.open(png).convert('RGB')
        fr = [im.crop((x := i % s['cols'] * s['w'], y := i // s['cols'] * s['h'], x + s['w'], y + s['h'])).resize((432, 312), Image.Resampling.LANCZOS) for i in range(s['n'])]
        pal = im.resize((im.width // 4, im.height // 4)).quantize(160)
        fr = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in fr]
        out = here.parent / f"{s['name']}.gif"
        fr[0].save(out, save_all=True, append_images=fr[1:], duration=[round(s['ms'])] * (s['n'] - 1) + [900], loop=0)
        print(out.name, s['n'], f'{out.stat().st_size // 1024}KB')
