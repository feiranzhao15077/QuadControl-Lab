from pathlib import Path
from html.parser import HTMLParser
import requests,json,hashlib
R=Path(__file__).resolve().parents[1]/'sources'/'parameter_review_20261110'
urls={
'emax1404':'https://shop.emaxmodel.com/products/emax-eco-micro-1404-2-4s-3700kv-6000kv-cw-brushless-motor-for-fpv-racing-rc-drone',
'emax2004':'https://shop.emaxmodel.com/products/emax-eco-ii-series-2004-1600kv-2000kv-2400kv-3000kv-brushless-motor-for-rc-drone-fpv-racing'}
class Tags(HTMLParser):
 def __init__(self):super().__init__();self.images=[]
 def handle_starttag(self,t,a):
  d=dict(a)
  if t=='img' and d.get('src'):self.images.append(d['src'])
records=[]
for name,url in urls.items():
 rec={'id':name,'url':url}
 try:
  resp=requests.get(url,timeout=30);resp.raise_for_status();(R/(name+'.html')).write_bytes(resp.content)
  p=Tags();p.feed(resp.text);images=list(dict.fromkeys(x for x in p.images if 'cdn.shopify' in x))
  rec.update(status='downloaded',sha256=hashlib.sha256(resp.content).hexdigest(),images=images)
 except Exception as e:rec.update(status='unavailable',error=str(e))
 records.append(rec)
(R/'emax_manifest.json').write_text(json.dumps(records,indent=2),encoding='utf-8')
for rec in records: print(json.dumps(rec,indent=2))
