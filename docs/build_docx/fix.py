import re,sys,html
p=sys.argv[1]; s=open(p).read()
TW=9026  # A4 text width with 1in margins
def fix_table(m):
    t=m.group(0)
    rows=re.findall(r'<w:tr>.*?</w:tr>',t,re.S)
    ncol=len(re.findall(r'<w:gridCol ',t))
    MW=[0]*ncol; L=[0]*ncol
    for r in rows:
        cells=re.findall(r'<w:tc>.*?</w:tc>',r,re.S)
        for i,c in enumerate(cells[:ncol]):
            txt=html.unescape(''.join(re.findall(r'<w:t[^>]*>([^<]*)</w:t>',c)))
            MW[i]=max(MW[i],max([len(w) for w in txt.split()]+[2]))
            L[i]=max(L[i],min(len(txt),70))
    base=[min(m,22)*105+240 for m in MW]
    rest=max(0,TW-sum(base)); extra=[max(0,l-m) for l,m in zip(L,MW)]; et=sum(extra) or 1
    W=[int(b+rest*e/et) for b,e in zip(base,extra)]
    if sum(W)>TW: W=[int(w*TW/sum(W)) for w in W]
    W[-1]+=TW-sum(W)
    t=re.sub(r'<w:tblW [^>]*/>',f'<w:tblW w:type="dxa" w:w="{TW}" />',t)
    t=re.sub(r'<w:tblGrid>.*?</w:tblGrid>','<w:tblGrid>'+''.join(f'<w:gridCol w:w="{w}" />' for w in W)+'</w:tblGrid>',t,flags=re.S)
    def row(rm):
        k=[0]
        def cell(cm):
            i=k[0]; k[0]+=1
            return f'<w:tc><w:tcPr><w:tcW w:w="{W[min(i,ncol-1)]}" w:type="dxa"/></w:tcPr>'
        return re.sub(r'<w:tc><w:tcPr />',cell,rm.group(0))
    return re.sub(r'<w:tr>.*?</w:tr>',row,t,flags=re.S)
s=re.sub(r'<w:tbl>.*?</w:tbl>',fix_table,s,flags=re.S)
MAXH=4500000; MAXW=int(TW*635)
def img(m):
    b=m.group(0)
    cx,cy=map(int,re.search(r'<wp:extent cx="(\d+)" cy="(\d+)"',b).groups())
    f=min(1,MAXH/cy,MAXW/cx)
    if f<1:
        b=b.replace(f'cx="{cx}" cy="{cy}"',f'cx="{int(cx*f)}" cy="{int(cy*f)}"')
    return b
s=re.sub(r'<w:drawing>.*?</w:drawing>',img,s,flags=re.S)
sect='<w:sectPr><w:pgSz w:w="11906" w:h="16838"/><w:pgMar w:top="1440" w:right="1440" w:bottom="1440" w:left="1440" w:header="708" w:footer="708" w:gutter="0"/></w:sectPr>'
s=re.sub(r'<w:sectPr\b.*?</w:sectPr>|<w:sectPr\s*/>','',s,flags=re.S)
s=s.replace('</w:body>',sect+'</w:body>')
open(p,'w').write(s)
