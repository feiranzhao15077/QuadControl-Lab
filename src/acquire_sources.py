"""Public original sources, explicit outcomes, no authentication or access bypass."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import json,hashlib,re,time
import requests
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'sources'/'parameter_review_20261110';OUT.mkdir(exist_ok=True)
SOURCES={
 'imamura2016.pdf':'https://www.jstage.jst.go.jp/article/jrobomech/28/3/28_334/_pdf',
 'porter2016.pdf':'https://researchmgt.monash.edu/ws/portalfiles/portal/202975072/180437864_oa.pdf',
 'foldable2018.pdf':'https://rpg.ifi.uzh.ch/docs/RAL18_Falanga.pdf',
 'cutler2015.pdf':'https://dspace.mit.edu/bitstreams/1cb676b7-c0e7-46b8-a4b1-a082ccbbd758/download',
 'hobbywing.pdf':'https://www.hobbywing.com/en/uploads/file/20221024/b3004bf25b5ffa47a79930b3cdb87c39.pdf',
 'f1404.html':'https://www.tmotorhobby.com/goods-1099.html',
 'kst_x06.html':'https://www.kstsz.com/kstsz_Product_2063755473.html'
}
def fetch(item):
 name,url=item;rec={'file':name,'url':url,'access_date':'2026-11-10'}
 try:
  r=requests.get(url,timeout=(10,35),headers={'User-Agent':'Mozilla/5.0'});rec.update(http_status=r.status_code,final_url=r.url)
  r.raise_for_status()
  if name.endswith('.pdf') and not r.content.startswith(b'%PDF'): raise ValueError('Not PDF response')
  (OUT/name).write_bytes(r.content);rec.update(status='downloaded',bytes=len(r.content),sha256=hashlib.sha256(r.content).hexdigest())
 except Exception as e:rec.update(status='unavailable',error=str(e))
 print(json.dumps(rec,ensure_ascii=False),flush=True);return rec
if __name__=='__main__':
 with ThreadPoolExecutor(max_workers=6) as pool: records=list(pool.map(fetch,SOURCES.items()))
 (OUT/'access_manifest.json').write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
