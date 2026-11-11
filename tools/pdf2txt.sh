#!/usr/bin/env bash
cd /home/yang/drone/refer || exit 1
for f in *.pdf; do
  b="${f%.pdf}"
  pdftotext -layout "$f" "/tmp/$b.txt" 2>/dev/null
  echo "$b : $(wc -l < "/tmp/$b.txt") lines"
done
