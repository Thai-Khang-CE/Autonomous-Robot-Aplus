#!/usr/bin/env python3
"""Summarize real Nav2 action results. CSV times are milliseconds."""
import argparse
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np
from PIL import Image


def legacy_report(d):
    maps=Path(__file__).resolve().parents[2]/'maps'
    summary=[]
    grouped={}
    fig,axes=plt.subplots(2,3,figsize=(13,8),layout='constrained')
    scenes=[('indoor','straight'),('indoor','wall'),('routes','routes'),
            ('short-inflation/routes','routes'),('passages','040'),('stationary','inserted')]
    for ax,(suite,case) in zip(axes.flat,scenes):
        indoor=suite in ('indoor','stationary')
        asset=maps/'aplus_indoor.png' if indoor else maps/'fixtures'/(Path(suite).name+'.png')
        extent=(-5.5,5.5,-4.5,4.5) if indoor else (-5,5,-5,5)
        ax.imshow(Image.open(asset),extent=extent,cmap='gray',interpolation='nearest',vmin=0,vmax=255)
        if suite=='stationary':
            ax.add_patch(plt.Rectangle((-.2,.95),.4,.4,color='#bb5835'))
        with (d/(suite+'-paths.csv')).open() as f:
            coords=defaultdict(list)
            for row in csv.DictReader(f):
                if row['case']==case and row.get('run','0')=='0':
                    coords[row['planner']].append([float(row['x']),float(row['y'])])
        for key,points in coords.items():
            xy=np.array(points)
            ax.plot(*xy.T,label='A*' if key=='AStar' else key,color='#026d95' if key=='Dijkstra' else '#db526b',
                    ls='-' if key=='Dijkstra' else '--',lw=2)
        if case=='inserted':ax.set(xlim=(-1.4,1.4),ylim=(-.25,2.5))
        if case=='040':ax.set(xlim=(-2.6,2.6),ylim=(-.1,2.1))
        ax.set(title=f'{suite} / {case}',xlabel='x (m)',ylabel='y (m)')
    axes[0,0].legend()
    fig.savefig(d/'paths.png',dpi=150);plt.close(fig)
    for file in sorted(d.rglob('*-metrics.csv')):
        groups=defaultdict(list)
        with file.open() as f:
            for r in csv.DictReader(f):groups[r['case'],r['planner']].append(r)
        for (case,planner),rows in groups.items():
            label='routes-0.20' if file.parent!=d else case
            for phase,subset in [('all',rows),('after_first',rows[1:])]:
                if not subset:continue
                ts=np.array([float(a['time_ms']) for a in subset])
                summary.append(dict(case=label,planner=planner,phase=phase,n=len(ts),
                    mean_ms=ts.mean(),median_ms=np.median(ts),std_ms=ts.std(),min_ms=ts.min(),max_ms=ts.max(),
                    first_ms=rows[0]['time_ms'],mean_latency_ms=np.mean([float(a['latency_ms']) for a in subset]),
                    distinct_lengths=len(set(a['length_m'] for a in subset)),status=rows[0]['status']))
                if phase=='all' and len(ts)>1 and rows[0]['status']=='4':grouped[label,planner]=ts
    with (d/'timing.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=summary[0]);w.writeheader();w.writerows(summary)
    fig,ax=plt.subplots(figsize=(10,4),layout='constrained')
    cases=sorted(set(c for c,_ in grouped))
    for key,shift,color in [('Dijkstra',-.16,'#026d95'),('AStar',.16,'#db526b')]:
        for i,case in enumerate(cases):
            v=grouped[case,key]
            ax.scatter(np.full(len(v),i+shift),v,color=color,alpha=.55,
                       label=('A*' if key=='AStar' else key) if i==0 else None)
    ax.set(xticks=range(len(cases)),xticklabels=cases,ylabel='Reported planning time (ms)',
           title='Successful planning requests on a static map')
    ax.legend();fig.savefig(d/'timing.png',dpi=150)



def read_metrics(directory):
    with (directory / 'metrics.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError('metrics.csv has no requests')
    required = {'case', 'run', 'phase', 'planner', 'status', 'error', 'time_ms', 'latency_ms'}
    if not required.issubset(rows[0]):
        raise ValueError('metrics.csv does not match compare_planners.py output')
    return rows


def statistics(values):
    values = np.array(values, dtype=float)
    if not len(values):
        return dict(n=0, mean=None, median=None, std=None, p95=None, min=None, max=None)
    return dict(n=len(values), mean=float(values.mean()), median=float(np.median(values)),
                std=float(values.std(ddof=1)) if len(values) > 1 else None, p95=float(np.percentile(values, 95)),
                min=float(values.min()), max=float(values.max()))


def summarize(rows):
    grouped = defaultdict(list)
    for row in rows:
        if row['phase'] == 'measured':
            grouped[row['case'], row['planner']].append(row)
    summaries = []
    fields = ('time_ms', 'latency_ms', 'length_m', 'clearance_lb_m', 'mean_raw',
              'cost_integral', 'start_err_m', 'end_err_m', 'poses')
    for (case, planner), requests in grouped.items():
        successes = [r for r in requests if r['status'] == '4' and r['error'] == '0' and int(r['poses']) > 0]
        checked = [r for r in requests if r['outcome_correct'] in ('True', 'False')]
        result = dict(case=case, planner=planner, requests=len(requests),
                      action_successes=len(successes),
                      valid_paths=sum(r['path_valid'] == 'True' for r in requests),
                      footprint_certified=sum(r['circle_ok'] == 'True' for r in requests),
                      expected_checks=len(checked),
                      expected_correct=sum(r['outcome_correct'] == 'True' for r in checked),
                      distinct_paths=len({r['path_hash'] for r in successes if r['path_hash']}))
        for field in fields:
            selected = requests if field == 'latency_ms' else successes
            stats = statistics([float(r[field]) for r in selected if r[field] != ''])
            result.update({field + '_' + key: value for key, value in stats.items()})
        summaries.append(result)
    return summaries


def render_report(directory, output):
    """Build figures and an offline HTML report from one comparison run."""
    import html
    import json
    import shutil

    directory = Path(directory).resolve()
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    figures = output / 'figures'
    figures.mkdir(exist_ok=True)
    rows = read_metrics(directory)
    manifest = json.loads((directory / 'manifest.json').read_text())
    summary = summarize(rows)
    if not summary:
        raise ValueError('No measured requests to report')
    with (output / 'summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=summary[0])
        writer.writeheader()
        writer.writerows(summary)
    if output != directory:
        for filename in ('metrics.csv', 'paths.csv', 'manifest.json'):
            shutil.copyfile(directory / filename, output / filename)
    cases = list(dict.fromkeys(row['case'] for row in rows))
    planners = [('Dijkstra', '#147ba0'), ('AStar', '#d14960')]
    with (directory / 'paths.csv').open(newline='') as stream:
        paths = list(csv.DictReader(stream))
    grid = np.load(directory / 'occupancy.npy')
    meta = manifest['costmap']
    origin_x, origin_y = meta['origin']
    resolution = meta['resolution']
    extent = (origin_x, origin_x + meta['width'] * resolution,
              origin_y, origin_y + meta['height'] * resolution)
    table = []
    sections = []

    def fmt(value):
        return '—' if value is None or value == '' else f'{float(value):.4f}'

    for case_index, case in enumerate(cases):
        case_rows = [r for r in rows if r['case'] == case and r['phase'] == 'measured']
        specification = next(c for c in manifest['cases'] if c['name'] == case)
        fig, ax = plt.subplots(figsize=(7, 6), layout='constrained')
        ax.imshow(np.where(grid < 0, 0.65, 1 - grid / 100), cmap='gray', vmin=0,
                  vmax=1, extent=extent, interpolation='nearest')
        for key, color in planners:
            successful_runs = [int(r['run']) for r in case_rows if r['planner'] == key
                               and r['status'] == '4' and r['error'] == '0' and int(r['poses']) > 0]
            if not successful_runs:
                continue
            run = min(successful_runs)
            points = sorted((p for p in paths if p['case'] == case and p['planner'] == key
                             and p['phase'] == 'measured' and int(p['run']) == run), key=lambda p: int(p['i']))
            if points:
                xy = np.array([[float(p['x']), float(p['y'])] for p in points])
                label = 'A*' if key == 'AStar' else key
                ax.plot(*xy.T, color=color, label=f'{label} (run {run})', lw=1.8,
                        linestyle='-' if key == 'Dijkstra' else '--')
        notes = []
        for field, marker, color in [('start', 'o', '#238147'), ('goal', '*', '#6a3f9e')]:
            x, y = specification[field][:2]
            if extent[0] <= x <= extent[1] and extent[2] <= y <= extent[3]:
                ax.plot(x, y, marker, color=color, ms=9, label=field.title())
            else:
                notes.append(f'{field.title()} outside map: ({x:g}, {y:g}) m')
        if not any(r['status'] == '4' and r['error'] == '0' and int(r['poses']) > 0 for r in case_rows):
            notes.append('No successful path returned')
        if notes:
            ax.text(0.02, 0.98, '\n'.join(notes), va='top', transform=ax.transAxes,
                    fontsize=9, bbox=dict(facecolor='white', alpha=0.9, edgecolor='none'))
        ax.set(title=f'Path overlay: {case}', xlabel='x (m)', ylabel='y (m)',
               aspect='equal', xlim=extent[:2], ylim=extent[2:])
        handles, _ = ax.get_legend_handles_labels()
        if handles:
            ax.legend(fontsize=9, loc='lower right')
        name = f'case_{case_index:03d}.png'
        fig.savefig(figures / name, dpi=160)
        fig.savefig(figures / f'case_{case_index:03d}.pdf')
        plt.close(fig)
        error_rows = []
        for key, color in planners:
            records = [r for r in case_rows if r['planner'] == key]
            counts = defaultdict(int)
            for row in records:
                counts[(row['status'], row['error_name'], row['validation_error'])] += 1
            for (status, error, validation), count in counts.items():
                error_rows.append('<tr>' + ''.join(f'<td>{html.escape(str(v))}</td>' for v in
                                  (key, status, error, validation, count)) + '</tr>')
        sections.append(f'<section><h2>{html.escape(case)}</h2>'
            f'<p>Start {html.escape(str(specification["start"]))} · Goal {html.escape(str(specification["goal"]))}'
            f' · Kỳ vọng {html.escape(specification["expected"])}</p>'
            f'<img src="figures/{name}" alt="Đường của {html.escape(case, quote=True)}">'
            '<table><tr><th>Planner</th><th>Status</th><th>Mã lỗi</th><th>Lỗi hậu kiểm</th><th>Số lượt</th></tr>'
            + ''.join(error_rows) + '</table></section>')
    for row in summary:
        checked = row['expected_checks']
        correctness = f"{row['expected_correct']}/{checked}" if checked else '—'
        values = [row['case'], row['planner'], f"{row['action_successes']}/{row['requests']}",
                  correctness, fmt(row['time_ms_mean']), fmt(row['time_ms_p95']),
                  fmt(row['latency_ms_mean']), fmt(row['length_m_mean']),
                  fmt(row['clearance_lb_m_min']), fmt(row['mean_raw_mean']),
                  f"{row['valid_paths']}/{row['requests']}",
                  f"{row['footprint_certified']}/{row['requests']}", row['distinct_paths']]
        table.append('<tr>' + ''.join(f'<td>{html.escape(str(v))}</td>' for v in values) + '</tr>')
    headers = ['Ca', 'Planner', 'Action thành công', 'Đúng kỳ vọng', 'Tính đường TB (ms)',
               'P95 (ms)', 'Độ trễ TB (ms)', 'Dài TB (m)', 'Khoảng hở thấp nhất (m)',
               'Cost TB', 'Tâm đường hợp lệ', 'Đạt cận footprint', 'Số đường khác nhau']
    warmup = [r for r in rows if r['phase'] == 'warmup']
    first_requests = ''.join('<tr>' + ''.join(f'<td>{html.escape(str(r[k]))}</td>' for k in
                           ('case', 'planner', 'run', 'status', 'time_ms', 'latency_ms')) + '</tr>' for r in warmup)
    measured = [r for r in rows if r['phase'] == 'measured']
    handles = [Patch(color=color, label='A*' if key == 'AStar' else key) for key, color in planners]

    successful_cases = [case for case in cases if any(
        r['case'] == case and r['action_successes'] for r in summary)]

    def figure(title, xlabel, selected_cases, outcome=False):
        fig, ax = plt.subplots(figsize=(9, max(3.8, 1.9 + 0.8 * len(selected_cases))),
                               layout='constrained')
        fig.get_layout_engine().set(rect=(0, 0.065, 1, 0.935))
        labels = selected_cases
        if outcome:
            labels = [case + '\n(expected: ' + next(c['expected'] for c in manifest['cases']
                                                  if c['name'] == case) + ')' for case in selected_cases]
        ax.set(title=title, xlabel=xlabel, ylabel='Start-goal case', yticks=range(len(selected_cases)),
               yticklabels=labels, ylim=(len(selected_cases) - 0.5, -0.5))
        ax.grid(axis='x', alpha=0.22)
        ax.set_axisbelow(True)
        ax.legend(handles=handles, loc='upper left', bbox_to_anchor=(0, 1.17),
                  ncol=2, frameon=False, fontsize=9)
        ax.title.set_position((0.5, 1.12))
        return fig, ax

    def save(fig, name):
        # PDF is vector output for reports; PNG is used by the offline HTML viewer.
        fig.savefig(figures / (name + '.png'), dpi=160)
        fig.savefig(figures / (name + '.pdf'))
        plt.close(fig)

    for field, name, title in [
            ('time_ms', 'planning_time', 'Planning time distribution — successful requests'),
            ('latency_ms', 'action_latency', 'Action round-trip latency — all completed requests')]:
        selected_cases = (successful_cases or cases) if field == 'time_ms' else cases
        fig, ax = figure(title, 'Time (ms); lower is better', selected_cases)
        all_values = []
        for index, (key, color) in enumerate(planners):
            for i, case in enumerate(selected_cases):
                requests = [r for r in measured if r['case'] == case and r['planner'] == key]
                if field == 'time_ms':
                    requests = [r for r in requests if r['status'] == '4' and r['error'] == '0' and int(r['poses']) > 0]
                values = [float(r[field]) for r in requests if r[field] != '']
                position = i + (index - 0.5) * 0.32
                if not values:
                    ax.text(0.02, position, 'N/A', color=color, va='center', transform=ax.get_yaxis_transform())
                    continue
                all_values.extend(values)
                ax.boxplot([values], positions=[position], widths=0.23, vert=False,
                           patch_artist=True, manage_ticks=False, showfliers=False, whis=1.5,
                           boxprops=dict(facecolor=color, alpha=0.35, edgecolor=color),
                           medianprops=dict(color='#202020', linewidth=1.5),
                           whiskerprops=dict(color=color), capprops=dict(color=color))
                # Every real sample, including outliers, remains visible. Offsets are deterministic.
                ax.scatter(values, position + np.linspace(-0.065, 0.065, len(values)),
                           color=color, alpha=0.5, s=12, zorder=3)
        if all_values and min(all_values) > 0:
            ax.set_xscale('log')
            ax.xaxis.set_major_locator(matplotlib.ticker.LogLocator(base=10, subs=(1, 2, 5)))
            ax.xaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda value, _: f'{value:g}'))
            ax.set_xlabel('Time (ms, log scale); lower is better')
        elif not all_values:
            ax.set(xticks=[], xlim=(0, 1))
        fig.text(0.5, 0.005, 'Box: IQR | line: median | whiskers: 1.5 × IQR | dots: all measured samples',
                 ha='center', fontsize=8)
        save(fig, name)

    for field, name, title, xlabel in [
            ('length_m_mean', 'path_length', 'Path length', 'Mean path length ± SD (m); lower is better'),
            ('clearance_lb_m_min', 'clearance', 'Conservative minimum obstacle clearance',
             'Minimum centerline clearance lower bound (m); higher is better'),
            ('mean_raw_mean', 'raw_cost', 'Costmap exposure (diagnostic)', 'Mean raw cost (cost units)'),
            ('cost_integral_mean', 'cost_integral', 'Integrated costmap exposure (diagnostic)',
             'Mean raw-cost integral (cost units × m)')]:
        selected_cases = successful_cases or cases
        fig, ax = figure(title, xlabel, selected_cases)
        available = []
        for index, (key, color) in enumerate(planners):
            for i, case in enumerate(selected_cases):
                row = next((r for r in summary if r['case'] == case and r['planner'] == key), None)
                value = row[field] if row else None
                position = i + (index - 0.5) * 0.32
                if value is None:
                    ax.text(0.02, position, 'N/A', color=color, va='center', transform=ax.get_yaxis_transform())
                    continue
                available.append(value)
                sd = row['length_m_std'] if field == 'length_m_mean' else None
                ax.barh(position, value, height=0.28, color=color,
                        xerr=sd if sd is not None and sd > 0 else None,
                        error_kw=dict(ecolor='#303030', capsize=3))
                ax.annotate(f'{value:.4g}', (value, position), xytext=(5, 0),
                            textcoords='offset points', va='center', fontsize=8)
        if not available:
            ax.set(xticks=[], xlim=(0, 1))
        elif min(available) >= 0:
            largest = max(available + [manifest['footprint_radius_m']]) if field == 'clearance_lb_m_min' else max(available)
            ax.set_xlim(left=0, right=largest * 1.2 if largest > 0 else 1)
        else:
            ax.margins(x=0.2)
        if field == 'clearance_lb_m_min':
            ax.axvline(manifest['footprint_radius_m'], color='#535353', ls=':', lw=1)
            fig.text(0.5, 0.005, 'Dotted line: circumscribed padded footprint radius; N/A: no successful path',
                     ha='center', fontsize=8)
        save(fig, name)

    fig, ax = figure('Planning success rate', 'Successful requests (%)', cases, outcome=True)
    for index, (key, color) in enumerate(planners):
        for i, case in enumerate(cases):
            row = next((r for r in summary if r['case'] == case and r['planner'] == key), None)
            if row and row['requests']:
                rate = 100 * row['action_successes'] / row['requests']
                position = i + (index - 0.5) * 0.32
                ax.barh(position, rate, height=0.28, color=color)
                ax.text(rate + 1.5, position, f"{row['action_successes']}/{row['requests']}",
                        va='center', fontsize=8, color=color)
    ax.set(xlim=(0, 119), xticks=[0, 25, 50, 75, 100])
    fig.text(0.5, 0.005, 'Expected-failure cases test rejection behavior; correctness is reported separately in the table.',
             ha='center', fontsize=8)
    save(fig, 'success_rate')
    validation = []
    for row in summary:
        values = (row['case'], 'A*' if row['planner'] == 'AStar' else row['planner'],
                  fmt(row['start_err_m_max']), fmt(row['end_err_m_max']),
                  fmt(row['poses_mean']), row['distinct_paths'])
        validation.append('<tr>' + ''.join(f'<td>{html.escape(str(v))}</td>' for v in values) + '</tr>')
    body = f'''<!doctype html><html lang="vi"><meta charset="utf-8">
<title>So sánh Dijkstra và A*</title><style>
body{{font:16px Arial,sans-serif;line-height:1.5;color:#18242e;margin:28px auto;padding:0 24px;max-width:1450px}}
h1,h2{{color:#155269}}section{{margin:34px 0}}img{{max-width:100%;height:auto}}table{{border-collapse:collapse;width:100%;font-size:13px}}
th,td{{padding:9px;border:1px solid #cdd7df;text-align:left}}th{{background:#e9f0f4}}.scroll{{overflow-x:auto}}code{{background:#eef2f5;padding:2px 5px}}
</style><h1>So sánh NavFn Dijkstra và A*</h1>
<p>NavFn {html.escape(manifest['navfn_version'])} · {manifest['runs']} lượt đo và {manifest['warmup']} lượt warmup mỗi ca/planner · Trạng thái phiên {html.escape(manifest['state'])}.</p>
<p>Hai planner dùng cùng map, start–goal, cấu hình và grid hậu kiểm. Đơn vị khoảng cách là mét.
Các lần lỗi được giữ trong bảng kết quả. Thời gian tính chỉ thống kê action thành công có đường;
độ trễ action gồm mọi kết quả. Độ lệch chuẩn trong summary.csv dùng n−1, để trống khi chỉ có một mẫu.
Mỗi hình so sánh một chỉ số giữa các ca; các ca không được gộp thành một mẫu chung.
Boxplot thời gian dùng hộp Q1–Q3, median và râu 1,5 IQR; mọi mẫu kể cả ngoại lệ được vẽ thành chấm.
Trục thời gian dùng log khi mọi giá trị dương. N/A là thiếu đường thành công, không phải giá trị 0.
Hình thời gian và chất lượng đường chỉ hiện các ca có ít nhất một đường thành công; nếu cả bộ không có đường, giữ N/A.
Các lượt lặp cùng start–goal đo độ biến động khi chạy, không thay thế số bài toán độc lập.</p>
<details><summary>Thống kê đầy đủ theo ca và planner</summary>
<div class="scroll"><table><tr>{''.join('<th>'+h+'</th>' for h in headers)}</tr>{''.join(table)}</table></div></details>
<h2>Kết quả benchmark chính</h2>
<p>Mọi tiêu đề, trục, chú giải và ghi chú trên hình dùng tiếng Anh. PDF vector nằm cạnh từng PNG trong figures/.</p>
<img src="figures/planning_time.png" alt="Planning time distribution">
<img src="figures/path_length.png" alt="Path length">
<img src="figures/clearance.png" alt="Conservative minimum obstacle clearance">
<img src="figures/success_rate.png" alt="Planning success rate">
<details><summary>Chi tiết giao tiếp, costmap và hậu kiểm endpoint</summary>
<img src="figures/action_latency.png" alt="Action round-trip latency">
<img src="figures/raw_cost.png" alt="Mean raw cost">
<img src="figures/cost_integral.png" alt="Integrated raw cost">
<table><tr><th>Ca</th><th>Planner</th><th>Sai số start lớn nhất (m)</th><th>Sai số goal lớn nhất (m)</th><th>Pose TB</th><th>Số đường khác nhau</th></tr>{''.join(validation)}</table>
</details>
<h2>Đường trên map</h2><p>Mỗi planner hiển thị đường của lượt đo thành công đầu tiên trong từng ca.
Ảnh minh họa không đại diện cho mọi đường nếu bảng ghi nhận nhiều path hash khác nhau.</p>
{''.join(sections)}
<h2>Cơ sở chọn cách trình bày</h2>
<p><a href="https://arxiv.org/abs/2203.03092">Hsueh et al., PathBench (2022), mục 6–7 và Hình 7–8</a>
trình bày các chỉ số hiệu năng riêng và các phân bố/kết hợp chỉ số để thấy đánh đổi.
<a href="https://www.cs.du.edu/~sturtevant/papers/benchmarks.pdf">Sturtevant (2012), mục III và VI</a>
nhấn mạnh bộ map/bài toán cụ thể và nhóm theo đặc tính bài toán.
<a href="https://files.sucan.ro/ioan/files/pubs/benchmarks_iros2012.pdf">Cohen, Şucan và Chitta (2012), mục IV–V</a>
trình bày thời gian, chất lượng đường và tỷ lệ thành công với thống kê theo môi trường.</p>
<p>Bố cục một hình/một chỉ số và boxplot ở đây là lựa chọn cho dữ liệu lặp của dự án.
Khoảng hở của báo cáo là cận dưới nhỏ nhất, khác với khoảng hở trung bình trong PathBench.
Không dùng độ dài A* hoặc Dijkstra làm ground truth tối ưu; NavFn dùng costmap có inflation và trích xuất đường liên tục.
Các chỉ số chưa đo như số nút mở rộng và bộ nhớ không được suy ra từ số waypoint.</p>
<h2>Warmup</h2><p>Các lượt này được loại khỏi thống kê chính. Lượt đầu mỗi ca có thể đã dùng tiến trình được làm nóng bởi ca trước.</p>
<table><tr><th>Ca</th><th>Planner</th><th>Lượt</th><th>Status</th><th>Tính đường (ms)</th><th>Độ trễ (ms)</th></tr>{first_requests}</table>
<h2>Cách kiểm và giới hạn</h2>
<p>Mọi đoạn đường được lấy mẫu cách nhau tối đa resolution/5. Khoảng hở tính tới mặt ô vuông occupied hoặc unknown và biên map,
trừ resolution/10 để có cận dưới liên tục. Phép chứng nhận footprint dùng vòng tròn bao polygon đã padding,
bán kính {manifest['footprint_radius_m']:.6f} m. Không đạt cận này nghĩa là chưa chứng nhận được polygon ở mọi hướng.
Tâm đường được kiểm theo allow_unknown của planner. Cost 253 bị chặn. Bảng cost là hậu kiểm trên raw master costmap,
không đồng nhất với potential NavFn. Số pose và số đường khác nhau không đại diện cho số nút tìm kiếm đã mở rộng.</p>
<p>Khác biệt hiệu năng phụ thuộc map, start–goal, inflation và môi trường chạy. Benchmark tính đường hình học;
các chỉ số bám đường, thời gian di chuyển và va chạm vật lý cần bài thử controller riêng.</p>
<p>Map SHA256 <code>{manifest['map_sha256']}</code><br>Image SHA256 <code>{manifest['image_sha256']}</code></p>
<p><a href="metrics.csv">Dữ liệu từng lượt</a> · <a href="paths.csv">Waypoint</a> · <a href="summary.csv">Thống kê đầy đủ</a> · <a href="manifest.json">Cấu hình và metadata</a></p></html>'''
    (output / 'report.html').write_text(body, encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('legacy_directory', type=Path, nargs='?')
    parser.add_argument('--input', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.input:
        if args.legacy_directory:
            parser.error('Use a positional legacy directory or --input')
        render_report(args.input, args.output or args.input)
    elif args.legacy_directory:
        if args.output:
            parser.error('--output requires --input')
        legacy_report(args.legacy_directory)
    else:
        parser.error('Provide --input and optionally --output, or a legacy directory')


if __name__ == '__main__':
    main()
