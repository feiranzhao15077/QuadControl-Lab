from pathlib import Path
from html.parser import HTMLParser
import json
import pymupdf
ROOT=Path(__file__).resolve().parents[1]/'sources'/'parameter_review_20261110'
class Tags(HTMLParser):
 def handle_starttag(self,tag,attrs):
  a=dict(attrs)
  if tag=='img':print(a)
if __name__=='__main__':
 print('MOTOR IMAGES');p=ROOT/'f1404.html'
 Tags().feed(p.read_text(errors='replace'))
 for p in ROOT.glob('*.pdf'):
  doc=pymupdf.open(p);print(p.name,len(doc))
  text=[]
  for i,page in enumerate(doc):text.append(f'\n=== PDF PAGE {i+1} ===\n'+page.get_text(sort=True))
  p.with_suffix('.txt').write_text(''.join(text),encoding='utf-8')
