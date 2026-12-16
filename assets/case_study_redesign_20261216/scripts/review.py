"""Render a self-contained Chinese review page from the report and print figures."""

from pathlib import Path
from base64 import b64encode
import json, markdown2

root = Path(__file__).resolve().parents[1]
s = json.loads((root / "summary.json").read_text())["flights"]
md = (root / "REPORT.md").read_text()
intro, *parts = md.split("\n### ")


def render(s):
    return markdown2.markdown(s, extras=["tables"])


html = """<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>第五章 · 飞行实验审阅</title><style>
body{margin:0 auto;max-width:910px;padding:22px 5vw 90px;color:#1b2a41;font:16px/1.8 system-ui,sans-serif;background:#fcfcfa}
h1{font-size:clamp(28px,4vw,40px);letter-spacing:.03em;margin:.2em 0}
h2{margin:45px 0 8px;color:#2b5b84}h3{font-size:21px;line-height:1.5;border-top:1px solid #cbd5e1;padding-top:20px}
p{margin:12px 0 18px}table{font-size:14px;display:block;overflow-x:auto;border-collapse:collapse;margin:20px 0;font-variant-numeric:tabular-nums}
th,td{padding:7px 13px;border-bottom:1px solid #dce2e9;white-space:nowrap}th{background:#e7eedf;text-align:left}
img{display:block;width:100%;max-width:780px;margin:auto}figure{background:white;margin:15px 0 25px;border:1px solid #dee5ee;padding:12px 8px}
figcaption{font-size:14px;color:#4a5568;text-align:center;margin-top:6px}nav{display:flex;flex-wrap:wrap;gap:9px;position:sticky;top:0;background:#fcfcfa;padding:12px 0;z-index:2}
a{color:#2b5b84;text-decoration:none;padding:3px 9px;border:1px solid #bdc8d7;border-radius:5px;font-size:14px}
section,details{scroll-margin:92px}summary{cursor:pointer;font-weight:bold;color:#2b5b84}
small{color:#486241;font-weight:bold}strong{color:#1b2a41}.bad{color:#963529}code{font-size:.92em}
@media print{nav{display:none}figure,table{break-inside:avoid}} </style>
<body><small>2026.12.16　/　AIRSIM　·　70 个航次　·　7 组对照</small>"""


def fig(num, label):
    b = b64encode((root / "figures" / f"Figure_5_{num}.png").read_bytes()).decode()
    return f'<figure><a style="padding:0;border:0" href="#img{num}" id="img{num}"><img alt="{label}" src="data:image/png;base64,{b}"></a><figcaption>图 5.{num}　{label}</figcaption></figure>'


groups = [
    (
        "II-1",
        "动力学",
        [
            (24, "持续风下的模型验证与闭环误差，右下为独立无风实验"),
            ("24_S", "补图 · 无风完整预测器的中止与饱和"),
        ],
    ),
    ("II-2", "PPO", [(25, "三个种子，训练和测试分别统计")]),
    ("II-3", "倾角保护", [(26, "种子 731，220 ms 预瞄与无保护对照")]),
    ("I-1", "权重", [(15, "PID 信号链与 LQR 水平位置权重")]),
    ("I-2", "提速", [(16, "同一空间轨迹的两档时长")]),
    ("I-3", "阵风", [(17, "风速注入窗口与电机活动度")]),
    ("I-4", "MPC", [(18, "预测速度分量箱的作用"), (19, "高速转弯中的备份接管与单步求解时间")]),
]
assert len(parts) == len(groups)
html += (
    render(intro)
    + "<nav>"
    + "".join(f'<a href="#{key}">{key} {label}</a>' for key, label, _ in groups)
    + '<a href="#runs">逐航次</a></nav>'
)
for (key, label, images), part in zip(groups, parts):
    title, body = part.split("\n", 1)
    assert title.startswith(key)
    html += (
        f'<section id="{key}"><h3>{title}</h3>'
        + "".join(fig(*item) for item in images)
        + render(body)
        + "</section>"
    )
html += '<details id="runs" open><summary>逐航次记录　·　运动段 RMS、全段最大误差和物理倾角</summary><table><tr><th>航次</th><th>状态</th><th>RMS (cm)</th><th>最大 (cm)</th><th>倾角 (°)</th><th>限幅 (%)</th><th>备份 (%)</th></tr>'
for k, r in s.items():
    status = "中止" if r["aborted"] else "超标" if r["status"] == "failed" else "通过"
    css = "bad" if status != "通过" else ""
    rms = "—" if r["rms_m"] is None else f"{r['rms_m'] * 100:.2f}"
    html += f"""<tr><td>{k}</td><td class="{css}">{status}</td><td>{rms}</td><td>{r["max_m"] * 100:.2f}</td><td>{r["tilt_deg"]:.2f}</td><td>{r["saturation_fraction"] * 100:.2f}</td><td>{r["backup_fraction"] * 100:.2f}</td></tr>"""
html += "</table></details></body></html>"
(root / "review.html").write_text(html)
