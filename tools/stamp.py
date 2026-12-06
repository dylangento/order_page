"""Give a new release tag to the configurator so visitors' browsers fetch fresh files.

Run before committing an update:   python tools/stamp.py
It rewrites the ?v=... on app.js in dist/index.html to the current date and time.
app.js and viewer.js then add the same tag to every file they load
(viewer.js, i18n.js, catalog.json, models and textures).
"""
import datetime, pathlib, re, sys

root = pathlib.Path(__file__).resolve().parent.parent
html = root / 'dist' / 'index.html'
s = html.read_text(encoding='utf-8')
tag = datetime.datetime.now().strftime('%Y%m%d-%H%M')
s2, n = re.subn(r'src="app\.js(\?v=[^"]*)?"', f'src="app.js?v={tag}"', s)
if n != 1:
    sys.exit('could not find the app.js script tag in dist/index.html')
html.write_text(s2, encoding='utf-8')
print('release tag:', tag)
