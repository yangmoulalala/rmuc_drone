#!/usr/bin/env bash
cd /home/yang/drone || exit 1
for f in sim/preflight_check.py tools/compare.py cfg M0_CHECKLIST.md \
         CRITICAL_FIXES.md FIXES_SUMMARY.md TRAINING_GUIDE.md \
         docs/04_fixes_applied.md sim/params.py; do
  if [ -e "$f" ]; then echo "EXISTS  $f"; else echo "MISSING $f"; fi
done
echo "--- cfg contents ---"
ls -la cfg 2>/dev/null
echo "--- sigma_v references ---"
grep -rn "sigma_v" sim tools train 2>/dev/null | head
echo "--- force_fresh_batch ---"
grep -rn "force_fresh_batch" sim tools train 2>/dev/null | head
echo "--- git ---"
git status --short 2>&1 | head -3
