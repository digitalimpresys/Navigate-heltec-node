# Builds p4/main/web_page.html.gz from web/index.html and the web/navplotter-*.js modules, exactly as
# tools/embed_web.py does for the Heltec node: the P4 serves the same web app. Run before idf.py build
# (the GitHub workflow does it).
import gzip, os

root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
MODULES = ("navplotter-meteo.js", "navplotter-mob.js", "navplotter-ancora.js", "navplotter-stima.js", "navplotter-bussola.js")
with open(os.path.join(root, "web", "index.html"), "rb") as f:
    page = f.read()
inline = b""
for name in MODULES:
    path = os.path.join(root, "web", name)
    if os.path.exists(path):
        with open(path, "rb") as f:
            inline += b"<script>\n" + f.read() + b"\n</script>\n"
end = page.rfind(b"</body>")
if inline and end >= 0:
    page = page[:end] + inline + page[end:]
data = gzip.compress(page, 9, mtime=0)
dst = os.path.join(root, "p4", "main", "web_page.html.gz")
with open(dst, "wb") as f:
    f.write(data)
print("embed_web: %d bytes -> %d bytes gzip" % (len(page), len(data)))
