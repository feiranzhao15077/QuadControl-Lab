from pathlib import Path
from html.parser import HTMLParser
from urllib.parse import urlsplit
from concurrent.futures import ThreadPoolExecutor
import posixpath,json,hashlib,requests
from PIL import Image,ImageOps,ImageDraw
ROOT=Path(__file__).resolve().parents[1]/'sources'/'parameter_review_20261110'
class Tags(HTMLParser):
 def __init__(self):super().__init__();self.urls=[]
 def handle_starttag(self,tag,attrs):
  a=dict(attrs);u=a.get('src','')
  if tag=='img' and 'bdimages/upload1' in u:
   path=posixpath.normpath(urlsplit(u).path)
   self.urls.append('https://en.tmotorhobby.com'+path)
parser=Tags();parser.feed((ROOT/'f1404.html').read_text(errors='replace'))
def fetch(url):
 rec={'url':url,'file':url.rsplit('/',1)[-1]}
 try:
  r=requests.get(url,timeout=(8,25));r.raise_for_status();data=r.content
  p=ROOT/rec['file'];p.write_bytes(data)
  im=Image.open(p);rec.update(status='downloaded',size=list(im.size),sha256=hashlib.sha256(data).hexdigest())
 except Exception as e:rec.update(status='failed',error=str(e))
 return rec
with ThreadPoolExecutor(max_workers=5) as pool:records=list(pool.map(fetch,dict.fromkeys(parser.urls)))
(ROOT/'motor_image_manifest_en.json').write_text(json.dumps(records,indent=2),encoding='utf-8')
ims=[]
for rec in records:
 if rec['status']=='downloaded':
  im=Image.open(ROOT/rec['file']).convert('RGB');im.thumbnail((550,900))
  panel=Image.new('RGB',(570,940),'white');panel.paste(im,(10,30));ImageDraw.Draw(panel).text((10,8),rec['file'],fill='black');ims.append(panel)
if ims:
 contact=Image.new('RGB',(570*4,940*((len(ims)+3)//4)),'#dddddd')
 for i,im in enumerate(ims):contact.paste(im,((i%4)*570,(i//4)*940))
 contact.save(ROOT/'motor_tables_contact.png')
print(json.dumps(records,indent=2))
