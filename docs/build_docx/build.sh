#!/bin/bash
# build.sh [NAME] : docs/NAME.md -> docs/NAME.docx (default NAME=thesis_log) (A4, bordered tables, captions under images)
set -e
NAME=${1:-thesis_log}
# input format: GitHub markdown for the log; pandoc markdown (with $math$ -> Word equations) for the thesis
FMT=${FMT:-gfm-implicit_figures}; [ "$NAME" = thesis ] && FMT=${FMT_THESIS:-markdown-implicit_figures}
D=/home/sai/slam-roma/docs/build_docx; W=$(mktemp -d)
P=/home/sai/.local/lib/python3.10/site-packages/pypandoc/files/pandoc
cd /home/sai/slam-roma/docs
python3 -c "
import re;s=open('$NAME.md').read()
s=re.sub(r'^(!\[[^\n]*\)\s*)\n(?=\S)',r'\1\n\n',s,flags=re.M)
open('$W/pre.md','w').write(s)"
$P $W/pre.md -f $FMT -o $W/raw.docx --reference-doc=$D/ref2.docx --resource-path=/home/sai/slam-roma/docs
mkdir $W/out && cd $W/out && unzip -q ../raw.docx
python3 $D/fix.py word/document.xml
python3 - <<'PY'
p='word/styles.xml'; s=open(p).read()
s=s.replace('<w:tcPr><w:shd w:color="auto" w:fill="E7EEF6" w:val="clear" />','<w:tcPr>',1)
i=s.find('</w:tcBorders>',s.find('w:type="firstRow"'))+len('</w:tcBorders>')
s=s[:i]+'<w:shd w:val="clear" w:color="auto" w:fill="E7EEF6"/>'+s[i:]
open(p,'w').write(s)
p='[Content_Types].xml'; s=open(p).read()
if 'Extension="png"' not in s: s=s.replace('<Default ','<Default Extension="png" ContentType="image/png"/><Default ',1)
open(p,'w').write(s)
PY
rm -f /home/sai/slam-roma/docs/$NAME.docx && zip -qXr /home/sai/slam-roma/docs/$NAME.docx . && zip -d /home/sai/slam-roma/docs/$NAME.docx '*/' >/dev/null 2>&1 || true
