"""Writes docs/simulation.html and docs/3d-model.html: libraries, font, model data and scripts in one file each, so that
the pages also open from the disk without internet. Also packs the print files and the CAD files into docs/downloads.
Run:  python build.py"""
import base64
import pathlib
import zipfile

HERE = pathlib.Path(__file__).parent
V = HERE / 'vendor'
read = lambda p: pathlib.Path(p).read_text(encoding='utf-8')

THREE_NOTE = '/*! three.js r147, MIT License, Copyright 2010-2022 three.js authors, https://threejs.org */\n'
FONT_NOTE = '/* Font: Barlow, SIL Open Font License 1.1, Copyright 2017 The Barlow Project Authors, https://github.com/jpt/barlow */\n'


def fonts():
    return FONT_NOTE + ''.join(
        f"@font-face{{font-family:Barlow;font-weight:{w};font-display:swap;src:url(data:font/woff2;base64,"
        f"{base64.b64encode((V / f'barlow-latin-{w}-normal.woff2').read_bytes()).decode()}) format('woff2')}}\n" for w in (400, 500, 600))


def build(src, out, scripts):
    page = read(src)
    parts = {'/*FONTS*/': fonts(), '/*THREE*/': THREE_NOTE + read(V / 'three.min.js'), '/*ORBIT*/': THREE_NOTE + read(V / 'OrbitControls.js'),
             '/*MODEL*/': read(HERE / 'model.json').strip(), **{k: read(p).strip() for k, p in scripts.items()}}
    for mark, text in parts.items():
        assert page.count(mark) == 1, (src, mark)
        if mark != '/*FONTS*/':
            assert '</script' not in text.lower(), mark
        page = page.replace(mark, text)
    for word in ('src="http', "src='http", '<link rel="stylesheet"', 'fetch(', '@import'):
        app = page.replace(parts['/*THREE*/'], '')                 # the library itself contains loaders that are not used here
        assert word not in app, word
    pathlib.Path(out).write_text(page, encoding='utf-8')
    print(out, round(len(page.encode()) / 1e6, 2), 'MB')


def pack(folder, out):
    """All files of a folder in one ZIP, with the print list and the licence. Fixed dates: same content, same file."""
    root = HERE.parent
    files = sorted((root / folder).iterdir()) + [root / 'print-list.csv', root / 'LICENSE']
    out.parent.mkdir(exist_ok=True)
    with zipfile.ZipFile(out, 'w') as z:
        for f in files:
            z.writestr(zipfile.ZipInfo(f'rack-robot-{folder}/{f.name}', (2026, 12, 16, 12, 0, 0)), f.read_bytes(), zipfile.ZIP_DEFLATED, 9)
    print(out, round(out.stat().st_size / 1e6, 2), 'MB')


if __name__ == '__main__':
    out = HERE.parent / 'docs'
    build(HERE / 'simulation.html', out / 'simulation.html', {'/*SIM-CORE*/': HERE / 'sim-core.js', '/*ROBOT-VIEW*/': HERE / 'robot-view.js', '/*SIM-PAGE*/': HERE / 'sim-page.js'})
    build(HERE / 'model.html', out / '3d-model.html', {'/*MODEL-PAGE*/': HERE / 'model-page.js'})
    for folder in ('stl', 'step'):
        pack(folder, out / 'downloads' / f'rack-robot-{folder}.zip')
