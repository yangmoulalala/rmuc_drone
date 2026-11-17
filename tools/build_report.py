"""Build the current deployed-policy dashboard from saved evaluation evidence."""
import argparse
import json
from pathlib import Path

ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument('--out', default='work/report.html')
ap.add_argument('--latest-results', help='Defaults to cfg/current-policy.json evaluation')
args = ap.parse_args()

results = Path(args.latest_results or json.loads(Path("cfg/current-policy.json").read_text())["evaluation"])
if not results.exists():
    ap.error(f"Latest results are missing: {results}")
payload = json.loads(results.read_text(encoding="utf-8"))
audit_path = results.parent / "domain-audit.json"
if audit_path.exists():
    payload["audit"] = json.loads(audit_path.read_text(encoding="utf-8"))
payload["source_path"] = str(results)
payload["report_path"] = str(results.parent / "report.md")
template_path = 'tools/hardware_report_template.html'
template = Path(template_path).read_text(encoding="utf-8")
embedded = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
html = template.replace("__LATEST_DATA__", embedded)
dest = Path(args.out)
dest.parent.mkdir(parents=True, exist_ok=True)
dest.write_text(html, encoding="utf-8")
print(f"wrote {dest}: latest 640x480 / 70 FPS report, {len(html)/1024:.0f} kB")
