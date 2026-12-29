"""Standard-library bench run reports."""
import csv
import json
import re
from datetime import datetime
from pathlib import Path


class BenchReportWriter:
    def __init__(self, run_name="gui_operator", output_root=None):
        root = Path(output_root) if output_root else (
            Path(__file__).resolve().parents[2] / "docs" / "验证记录" / "bench_runs")
        stem = datetime.now().strftime("%Y%m%d_%H%M%S_") + re.sub(r"[^\w.-]", "_", run_name)
        self.run_dir = root / stem
        index = 0
        while True:
            try:
                self.run_dir.mkdir(parents=True)
                break
            except FileExistsError:
                index += 1
                self.run_dir = root / f"{stem}_{index}"
        self.steps, self.issues = [], []

    def record_step(self, step_id, title, stage, status, duration_s, detail="", metrics=None,
                    screenshot_path=None):
        if status not in ("PASS", "FAIL", "SKIP", "WARN", "MANUAL"):
            raise ValueError(status)
        self.steps.append(dict(step_id=step_id, title=title, stage=stage, status=status,
                               duration_s=duration_s, detail=detail, metrics=metrics or {},
                               screenshot_path=str(screenshot_path) if screenshot_path else None))

    def record_issue(self, severity, stage, title, symptom, evidence="", suggested_action=""):
        self.issues.append(dict(severity=severity, stage=stage, title=title, symptom=symptom,
                                evidence=evidence, suggested_action=suggested_action))

    def write_csv(self, filename, headers, rows):
        if Path(filename).name != str(filename) or Path(filename).suffix.lower() != ".csv":
            raise ValueError(filename)
        path = self.run_dir / filename
        with path.open("w", encoding="utf-8-sig", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(headers)
            writer.writerows(rows)
        return path

    def finalize(self, metadata=None) -> Path:
        def write(name, content):
            tmp = self.run_dir / (name + ".tmp")
            tmp.write_text(content + "\n", encoding="utf-8")
            tmp.replace(self.run_dir / name)

        def dump(value):
            return json.dumps(value, ensure_ascii=False, indent=2, default=str, allow_nan=False)

        summary = dict(metadata=metadata or {}, steps=self.steps, issues=self.issues)
        report = ["# 台架验收", dump(summary["metadata"]), "[问题清单](issues.md)"]
        for s in self.steps:
            report.extend([f"## {s['step_id']} · {s['title']} · {s['status']} ({s['duration_s']:.3f} s)",
                           s["detail"], " ".join(f"{k}={v}" for k, v in s["metrics"].items())])
            if s["screenshot_path"]:
                report.append(f"![界面]({s['screenshot_path']})")
        report.extend(f"[{p.name}]({p.name})" for p in sorted(self.run_dir.glob("*.csv")))
        issues = ["# 问题清单" if self.issues else "# 问题清单\n\n无记录"]
        for i in self.issues:
            issues.extend([f"## {i['severity']} · {i['stage']} · {i['title']}",
                           i["symptom"], i["evidence"], i["suggested_action"]])
        write("report.md", "\n\n".join(report))
        write("issues.md", "\n\n".join(issues))
        write("summary.json", dump(summary))
        return self.run_dir
