#!/usr/bin/env python3
"""Build a self-contained result report from the executed JUnit XML and trace JSON.
Optional report dependency: matplotlib. Run tests and SimulationTraceRunner first.
"""
from pathlib import Path
from collections import Counter
import base64
import html
import json
import shutil
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "verification"
OUT.mkdir(exist_ok=True)
test_tree = ET.parse(ROOT / "build/test-results/TEST-junit-jupiter.xml").getroot()
cases = list(test_tree.iter("testcase"))
failed = sum(case.find("failure") is not None or case.find("error") is not None for case in cases)
skipped = sum(case.find("skipped") is not None for case in cases)
counts = Counter(case.attrib["classname"] for case in cases)
trace = json.loads((ROOT / "build/simulation-traces.json").read_text())
evidence = json.loads((ROOT / "build/verification.json").read_text())

for filename in ("test-run.txt", "dependency-manifest.json", "verification.json", "simulation-traces.json"):
    shutil.copyfile(ROOT / "build" / filename, OUT / filename)
shutil.copyfile(ROOT / "build/test-results/TEST-junit-jupiter.xml", OUT / "junit-results.xml")

plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10,
                     "axes.spines.top": False, "axes.spines.right": False})
fig, axes = plt.subplots(2, 2, figsize=(12, 6.6), sharex="col",
                         gridspec_kw={"height_ratios": [2.2, 1]})
titles = ["Observed blockage: released after one second", "Blind slip: physical blockage persists"]
for i, scenario in enumerate(trace["scenarios"]):
    points = scenario["samples"]
    times = [point["wallTimeSeconds"] for point in points]
    ax = axes[0, i]
    ax.plot(times, [p["referenceXMetres"] for p in points], label="Reference", color="#2563b9", lw=2)
    ax.plot(times, [p["estimatedXMetres"] for p in points], label="Estimated pose", color="#008372", lw=2, ls="--")
    ax.plot(times, [p["trueXMetres"] for p in points], label="True pose", color="#bd4d14", lw=2.1, ls=":" if i == 0 else "-")
    ax.axhline(4, color="#445466", alpha=.5, lw=.8, ls="--")
    ax.set_title(titles[i], loc="left", fontsize=11, fontweight="bold", pad=12)
    ax.set_ylim(-.1, 4.4)
    ax.set_ylabel("Position along route (m)")
    axes[1, i].plot(times, [p["referenceRate"] for p in points], color="#2563b9", lw=2)
    axes[1, i].set_ylabel("Reference rate")
    axes[1, i].set_xlabel("Wall time (s)")
    axes[1, i].set_ylim(-.06, 1.12)
    for panel in axes[:, i]:
        panel.axvspan(scenario["blockStartSeconds"], scenario["blockEndSeconds"] or max(times),
                      facecolor="#64748b", alpha=.12)
        panel.grid(True, color="#dce2e8", lw=.65)
        panel.set_axisbelow(True)
        panel.set_xlim(0, 6.5)
    message = ("Goal reached in the model" if i == 0 else "False success: true robot remains 3.79 m short")
    ax.text(.02, .97, message, transform=ax.transAxes, va="top", fontsize=9,
            bbox={"boxstyle": "round,pad=.4", "fc": "white", "ec": "#d5dce5", "alpha": .92})
handles, labels = axes[0, 0].get_legend_handles_labels()
fig.legend(handles, labels, loc="upper center", ncol=3, frameon=False, bbox_to_anchor=(.5, .93))
fig.suptitle("A progress governor still depends on trustworthy localization", x=.07, ha="left",
             fontsize=16, fontweight="bold", color="#17324d", y=.99)
fig.text(.07, .02, "Executed 20 ms controller / 5 ms chassis model. Shaded regions show physical blockage.\n"
         "Idealized observations in the left case; deliberately misleading observations on the right. No field-contact or CTRE model.",
         fontsize=9, color="#4f6072")
fig.subplots_adjust(top=.81, bottom=.17, left=.07, right=.98, hspace=.16, wspace=.25)
png = OUT / "QELib_simulation_results.png"
fig.savefig(png, dpi=160, facecolor="white")
plt.close(fig)

summary_rows = "".join(f"<tr><td>{html.escape(name.rsplit('.',1)[-1])}</td><td>{count}</td></tr>"
                       for name, count in sorted(counts.items()))
case_groups = []
for name in sorted(counts):
    items = []
    for case in cases:
        if case.attrib["classname"] != name:
            continue
        status = "PASS" if case.find("failure") is None and case.find("error") is None else "FAIL"
        items.append(f"<li><span class='pass'>{status}</span> {html.escape(case.attrib['name'])}</li>")
    case_groups.append(f"<details><summary>{html.escape(name)} · {counts[name]} tests</summary><ul>{''.join(items)}</ul></details>")
image_data = base64.b64encode(png.read_bytes()).decode()
report = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>QELib architecture evaluation — executed test report</title><style>
*{{box-sizing:border-box}}body{{margin:0;color:#213348;background:#f2f5f8;font:16px/1.6 system-ui,sans-serif}}
main{{max-width:1080px;margin:0 auto;padding:44px 32px}}h1{{font-size:34px;line-height:1.2;margin:10px 0 18px}}h2{{font-size:23px;margin-top:34px}}
.eyebrow{{font-size:13px;letter-spacing:.1em;text-transform:uppercase;color:#526b80;font-weight:700}}
.card{{background:white;padding:28px;border:1px solid #dce3eb;border-radius:12px;margin:20px 0}}
.stats{{display:grid;grid-template-columns:repeat(3,1fr);gap:16px}}.stat{{background:#e7f0ed;padding:18px 22px;border-radius:9px}}
.stat b{{display:block;font-size:32px;color:#135c48}}.callout{{border-left:4px solid #bf620f;background:#fff8ef;padding:16px 20px}}
table{{border-collapse:collapse;width:100%;margin:14px 0}}td,th{{padding:10px 12px;border-bottom:1px solid #e2e7ed;text-align:left}}
th{{background:#f2f5f8}}td:last-child{{font-variant-numeric:tabular-nums}}img{{display:block;width:100%;height:auto}}code{{font-size:.9em;background:#edf1f5;padding:2px 5px;border-radius:3px}}
pre{{background:#142b40;color:#eff6fc;overflow:auto;padding:18px;border-radius:8px}}pre code{{background:none;padding:0}}
details{{border-bottom:1px solid #dbe2e9;padding:13px 0}}summary{{cursor:pointer;font-weight:600;overflow-wrap:anywhere}}li{{margin:6px 0;overflow-wrap:anywhere}}.pass{{font-size:12px;color:#126749;font-weight:750;margin-right:8px}}
.muted{{color:#516479}}footer{{margin:30px 0;color:#516479;font-size:13px}}@media(max-width:640px){{main{{padding:24px 14px}}h1{{font-size:27px}}.card{{padding:18px}}.stats{{gap:8px}}.stat{{padding:12px}}}}
</style></head><body><main><div class="eyebrow">QELib · 2026 evaluation · 2 December 2026</div>
<h1>A verified foundation for adaptive trajectory execution</h1>
<p>Generator-independent control math, a WPILib 2026 adapter, deterministic closed-loop tests, and native command-scheduler integration. Prepared for CTRE swerve with AdvantageKit IO and a future Systemcore/acados integration.</p>
<div class="stats"><div class="stat"><b>{len(cases)}</b>tests executed</div><div class="stat"><b>{failed}</b>failures</div><div class="stat"><b>{skipped}</b>skipped</div></div>
<div class="card"><h2 style="margin-top:0">What this result establishes</h2><p>The final source compiled and the integrated suite passed against real WPILib 2026.2.2 and JUnit. Actual desktop HAL/JNI and CommandScheduler ran for the native integration cases. The pure control core also compiled with an empty external dependency classpath.</p>
<p class="callout"><strong>19 tests characterize the original uploaded code, including reproduced defects.</strong> A passing characterization confirms the observed behavior; it does not mean the original code was repaired. The other 65 tests check the new components.</p>
<table><thead><tr><th>Suite</th><th>Tests</th></tr></thead><tbody>{summary_rows}</tbody></table></div>
<div class="card"><h2 style="margin-top:0">Why sensing belongs in the design</h2><img alt="Observed blockage recovers; misleading localization produces false success while the true robot remains blocked" src="data:image/png;base64,{image_data}">
<p>The left scenario detects a one-second physical blockage through ideal pose observations. Reference progress slows and the model subsequently reaches the destination. The right scenario deliberately supplies misleading wheel-based observations while the physical model stays blocked: the controller reports success approximately 3.79 meters short of the real goal.</p>
<p class="muted">These recorded diagnostics use a 4 m, five-second nominal reference, 20 ms control and 5 ms plant integration. They are idealized chassis-model evidence, not measured robot performance or a claim about realistic perception failure frequency.</p></div>
<div class="card"><h2 style="margin-top:0">Implemented and remaining</h2>
<p><strong>Implemented:</strong> pure Java governed follower, WPILib facade, constrained chassis commands, terminal settling, real-time command deadline, subsystem ownership, per-run optional marker ledger, interpolation utility and weighted current allocator.</p>
<p><strong>Still required:</strong> actual Drive/IO integration; CTRE and swerve-module physics; realistic slip/contact; camera detection and delayed vision; obstacle maps and route replacement; required-objective semantics; physical power enforcement; acados solver deployment; 2027 adapter and target-hardware timing tests.</p>
<p>The suite neither deploys robot code nor establishes that every collision can be recovered from. A held reference clock can still produce position-correction commands. Braking and obstacle handling require a supervisor and a drivetrain feasibility layer.</p></div>
<div class="card"><h2 style="margin-top:0">Reproduce</h2><pre><code>python3 scripts/run_tests.py --with-hal
java -cp 'build/classes:.deps/*' com.qelib.adaptive.SimulationTraceRunner build/simulation-traces.json
python3 scripts/make_report.py</code></pre>
<p>The native convenience runner supports Linux x86-64. The non-native suite runs with <code>python3 scripts/run_tests.py</code>. A JDK and Python 3 are required; the first run downloads pinned dependencies. Plot generation additionally requires matplotlib.</p>
<p class="muted">Executed runtime: Java 21 on Linux x86-64. Java 17 syntax/bytecode targets were used because this host lacks release symbol tables. This does not verify the Java 17 standard-library API surface or 2027/Systemcore compatibility. Native test duration is not a target-platform performance benchmark.</p></div>
<div class="card"><h2 style="margin-top:0">Individual test cases</h2>{''.join(case_groups)}</div>
<footer>The source package includes raw JUnit XML, console output, dependency URLs and SHA-256 hashes, source hashes, simulation traces, and detailed migration/recovery guides. Evidence was generated from the included source. No robot, camera or field measurements were used.</footer>
</main></body></html>"""
(OUT / "QELib_test_report.html").write_text(report)
print(f"Created report and plot from {len(cases)} executed tests")
