import glob
import sys

import pdfplumber

for f in sorted(glob.glob("/home/yang/drone/refer/*.pdf")):
    print("=" * 70)
    print(f)
    with pdfplumber.open(f) as d:
        print("pages:", len(d.pages))
        for i in range(min(2, len(d.pages))):
            t = d.pages[i].extract_text() or ""
            print(f"--- p{i+1} ---")
            print(t[:1200])
