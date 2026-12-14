#!/usr/bin/env python3
"""
Inspection report as PDF: roof view with all modules and their thermal result.

Liest die eingefrorene Modulkarte (/pv/modules/map) und den Thermalbericht
(/pv/thermal/report), beide mit transient_local, also auch nach der Landung abrufbar,
solange pv_perception läuft.

    ros2 run pv_perception pv_report.py
    ros2 run pv_perception pv_report.py --output ~/berichte/haus01.pdf
"""

import argparse
from datetime import datetime
import math
import os
import sys

import matplotlib

matplotlib.use('Agg')  # kein Fenster nötig
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import Patch, Polygon  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

# States as in pv_interfaces/msg/ModuleMeasurement.msg
UNOBSERVED, REJECTED, VALID_NORMAL, VALID_HOTSPOT = 0, 1, 2, 3
RESULT_TEXT = {
    UNOBSERVED: 'not measured',
    REJECTED: 'rejected',
    VALID_NORMAL: 'OK',
    VALID_HOTSPOT: 'Hotspot',
}
HOTSPOT_RED = '#d7301f'
HOTSPOT_TEXT_RED = '#b0201b'

plt.rcParams.update({
    'font.family': 'DejaVu Sans',
    'font.size': 9,
    'axes.linewidth': 0.6,
    'xtick.major.width': 0.6,
    'ytick.major.width': 0.6,
    'pdf.fonttype': 42,
})


# ---------------------------------------------------------------------------
# Geometry (no ROS, so the layout can be tested without a running system)
# ---------------------------------------------------------------------------
def quat_to_matrix(x, y, z, w):
    """Rotation matrix (rows) from a quaternion."""
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def module_corners_xy(m):
    """
    The 4 corners of a module seen from above (x, y in map).

    Module map convention: local x = width, local y = height, z = normal.
    """
    r = quat_to_matrix(*m['q'])
    hw, hh = m['width'] / 2.0, m['height'] / 2.0
    return [(m['x'] + r[0][0] * u + r[0][1] * v, m['y'] + r[1][0] * u + r[1][1] * v)
            for u, v in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh))]


def tilt_deg(m):
    """Tilt of the module against the horizontal."""
    r = quat_to_matrix(*m['q'])
    return math.degrees(math.acos(min(1.0, abs(r[2][2]))))


def fmt_temp(value):
    """Format finite temperature values consistently for the PDF table."""
    return '–' if value is None or not math.isfinite(value) else f'{value:.1f}'


def state_of(measurements, module_id):
    """Look up the state of one module without treating missing data as a normal reading."""
    entry = measurements.get(module_id)
    return UNOBSERVED if entry is None else entry['state']


# ---------------------------------------------------------------------------
# PDF
# ---------------------------------------------------------------------------
def _footer(fig, page, pages, meta):
    """Keep page numbering and mission metadata consistent across PDF pages."""
    fig.add_artist(plt.Line2D([0.08, 0.92], [0.045, 0.045], color='black', lw=0.5))
    fig.text(0.08, 0.028, f"{meta['house_id']} · Mission {meta['mission_id'][:8]}",
             fontsize=7.5)
    fig.text(0.92, 0.028, f'Page {page} of {pages}', fontsize=7.5, ha='right')


def _page_title(fig, title, right_text=''):
    """Align page heading and optional supplementary text."""
    fig.text(0.08, 0.955, title, fontsize=15 if right_text else 13, weight='bold')
    if right_text:
        fig.text(0.92, 0.955, right_text, fontsize=9, ha='right')
    fig.add_artist(plt.Line2D([0.08, 0.92], [0.945, 0.945], color='black', lw=0.8))


def render_report(meta, modules, measurements, path):
    """
    Write the report (A4 portrait, 2 pages).

    meta:          dict with house_id, mission_id, created, author (may be empty)
    modules:       list of dicts: id, x, y, z, q (x, y, z, w), width, height
    measurements:  dict id -> dict state, mean, max, pixels, reason
    """
    measured = [m for m in modules
                if state_of(measurements, m['id']) in (VALID_NORMAL, VALID_HOTSPOT)]
    hotspots = sorted(m['id'] for m in modules
                      if state_of(measurements, m['id']) == VALID_HOTSPOT)
    open_ids = sorted(m['id'] for m in modules
                      if state_of(measurements, m['id']) in (UNOBSERVED, REJECTED))

    with PdfPages(path) as pdf:
        # ---------------- Page 1: roof view and findings ----------------
        fig = plt.figure(figsize=(8.27, 11.69))  # A4 portrait
        _page_title(fig, 'Thermographic Inspection – PV System', meta['created'].split()[0])

        info = [('Object', meta['house_id']), ('Date', meta['created']),
                ('Mission', meta['mission_id'])]
        if meta.get('author'):
            info.append(('Inspector', meta['author']))
        y = 0.925
        for i, (key, value) in enumerate(info):
            x = 0.08 if i % 2 == 0 else 0.52
            fig.text(x, y, key, fontsize=8, color='#555555')
            fig.text(x + 0.11, y, value, fontsize=8.5)
            if i % 2 == 1:
                y -= 0.018

        ax = fig.add_axes([0.10, 0.27, 0.82, 0.60])
        for m in modules:
            state = state_of(measurements, m['id'])
            hot = state == VALID_HOTSPOT
            ax.add_patch(Polygon(module_corners_xy(m), closed=True,
                                 facecolor=HOTSPOT_RED if hot else 'white',
                                 edgecolor='black', linewidth=0.8,
                                 hatch={REJECTED: '////', UNOBSERVED: '....'}.get(state)))
            hatched = state in (REJECTED, UNOBSERVED)
            ax.text(m['x'], m['y'] + 0.25, str(m['id']), ha='center', va='center',
                    fontsize=10, color='white' if hot else 'black',
                    bbox={'facecolor': 'white', 'edgecolor': 'none', 'pad': 1.5}
                    if hatched else None)
            entry = measurements.get(m['id'])
            if entry is not None and state in (VALID_NORMAL, VALID_HOTSPOT):
                ax.text(m['x'], m['y'] - 0.3, f"{entry['max']:.0f} °C", ha='center',
                        va='center', fontsize=7.5, color='white' if hot else '#444444')

        xs = [c[0] for m in modules for c in module_corners_xy(m)]
        ys = [c[1] for m in modules for c in module_corners_xy(m)]
        pad = 0.8
        ax.set_xlim(min(xs) - pad, max(xs) + pad)
        ax.set_ylim(min(ys) - pad, max(ys) + pad)
        ax.set_aspect('equal')
        ax.grid(True, color='#d9d9d9', linewidth=0.4)
        ax.set_axisbelow(True)
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        ax.tick_params(labelsize=8)
        ax.annotate('N', xy=(0.975, 0.97), xytext=(0.975, 0.89), xycoords='axes fraction',
                    ha='center', va='center', fontsize=9,
                    arrowprops={'arrowstyle': '-|>', 'color': 'black', 'lw': 0.8})

        # Small key, only for the states that occur
        used = {state_of(measurements, m['id']) for m in modules}
        key = [(VALID_NORMAL, Patch(facecolor='white', edgecolor='black', label='OK')),
               (VALID_HOTSPOT, Patch(facecolor=HOTSPOT_RED, edgecolor='black',
                                     label='Hotspot')),
               (REJECTED, Patch(facecolor='white', edgecolor='black', hatch='////',
                                label='rejected')),
               (UNOBSERVED, Patch(facecolor='white', edgecolor='black', hatch='....',
                                  label='not measured'))]
        fig.legend(handles=[patch for state, patch in key if state in used],
                   loc='upper left', bbox_to_anchor=(0.095, 0.255), ncol=4, frameon=False,
                   fontsize=8, handlelength=1.6, columnspacing=1.6)

        fig.text(0.08, 0.205, 'Findings', fontsize=11, weight='bold')
        lines = [
            f'Modules inspected: {len(measured)} of {len(modules)}',
            'Hotspots: ' + (', '.join(f'module {i}' for i in hotspots) if hotspots else 'none'),
        ]
        if open_ids:
            lines.append('No valid measurement (not rated as fault-free): '
                         + ', '.join(f'module {i}' for i in open_ids))
        for i, line in enumerate(lines):
            fig.text(0.08, 0.18 - i * 0.02, line, fontsize=9.5)

        _footer(fig, 1, 2, meta)
        pdf.savefig(fig)
        plt.close(fig)

        # ---------------- Page 2: measurements ----------------
        fig = plt.figure(figsize=(8.27, 11.69))
        _page_title(fig, 'Measurements per Module')
        rows = []
        for m in sorted(modules, key=lambda mm: mm['id']):
            entry = measurements.get(m['id'])
            rows.append([
                str(m['id']), f"{m['x']:.2f}", f"{m['y']:.2f}", f"{m['z']:.2f}",
                f'{tilt_deg(m):.0f}°',
                fmt_temp(None if entry is None else entry['mean']),
                fmt_temp(None if entry is None else entry['max']),
                RESULT_TEXT[state_of(measurements, m['id'])],
            ])
        ax = fig.add_axes([0.08, 0.10, 0.84, 0.82])
        ax.axis('off')
        table = ax.table(cellText=rows,
                         colLabels=['Module', 'x [m]', 'y [m]', 'z [m]', 'Tilt',
                                    'T mean [°C]', 'T max [°C]', 'Result'],
                         colWidths=[0.09, 0.11, 0.11, 0.11, 0.10, 0.15, 0.14, 0.19],
                         loc='upper center', cellLoc='center', edges='horizontal')
        table.auto_set_font_size(False)
        table.set_fontsize(8.5)
        table.scale(1.0, 1.35)
        for (r, _c), cell in table.get_celld().items():
            cell.set_linewidth(0.4)
            cell.set_edgecolor('#999999')
            if r == 0:
                cell.set_text_props(weight='bold')
                cell.set_linewidth(0.8)
                cell.set_edgecolor('black')
            elif rows[r - 1][-1] == RESULT_TEXT[VALID_HOTSPOT]:
                cell.set_text_props(weight='bold', color=HOTSPOT_TEXT_RED)

        _footer(fig, 2, 2, meta)
        pdf.savefig(fig)
        plt.close(fig)

        info = pdf.infodict()
        info['Title'] = f"PV inspection report {meta['house_id']}"
        info['Subject'] = f"Mission {meta['mission_id']}"
        if meta.get('author'):
            info['Author'] = meta['author']


REPORT_AUTHOR = ''


# ---------------------------------------------------------------------------
# ROS: Karte und Bericht abholen
# ---------------------------------------------------------------------------
def fetch_from_ros(timeout_s, watch=False):
    """Wait for a consistent set of context, frozen map and thermal report messages."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from pv_interfaces.msg import MissionContext, ModuleMap, ThermalReport

    rclpy.init()
    node = Node('pv_report_watcher' if watch else 'pv_report')
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    got = {}
    node.create_subscription(ModuleMap, '/pv/modules/map', lambda m: got.__setitem__('map', m),
                             latched)
    node.create_subscription(ThermalReport, '/pv/thermal/report',
                             lambda m: got.__setitem__('report', m), latched)
    node.create_subscription(MissionContext, '/pv/mission/context',
                             lambda m: got.__setitem__('context', m), latched)
    start = node.get_clock().now()
    try:
        if watch:
            print('Warte auf Missionsende und passende Messdaten …')
            last = None
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.5)
                context = got.get('context')
                if context is None or context.active or context.phase != MissionContext.FINISHED:
                    continue
                key = uuid_text(context.mission_id.uuid)
                if key == last or not matches(context, got.get('map'), got.get('report')):
                    continue
                last = key
                path = os.path.expanduser(f'~/pv_berichte/pv_{key}.pdf')
                if os.path.exists(path):
                    continue
                try:
                    save_report(got['map'], got['report'], context, path)
                except Exception as exc:
                    node.get_logger().error(f'PDF-Erstellung fehlgeschlagen: {exc}')
            return
        while rclpy.ok() and not {'map', 'report', 'context'} <= got.keys():
            rclpy.spin_once(node, timeout_sec=0.2)
            if (node.get_clock().now() - start).nanoseconds * 1e-9 > timeout_s:
                break
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return got.get('map'), got.get('report'), got.get('context')


def uuid_text(raw):
    """Convert the ROS UUID byte array to its printable mission identifier."""
    h = ''.join(f'{b:02x}' for b in raw)
    return f'{h[:8]}-{h[8:12]}-{h[12:16]}-{h[16:20]}-{h[20:]}' if len(h) == 32 else h


def matches(context, module_map, report):
    """Reject reports belonging to another mission or a different map revision."""
    return (
        module_map is not None and module_map.frozen and bool(module_map.modules)
        and report is not None
        and bytes(context.mission_id.uuid) == bytes(module_map.mission_id.uuid)
        == bytes(report.mission_id.uuid)
        and report.module_map_revision == module_map.revision
    )


def main():
    """Choose a one-off export or watch completed missions for automatic PDF generation."""
    parser = argparse.ArgumentParser(description='Erstellt den PV-Inspektionsbericht als PDF.')
    stamp = datetime.now().strftime('%Y-%m-%d_%H-%M')
    parser.add_argument('--output', default=os.path.expanduser(f'~/pv_bericht_{stamp}.pdf'),
                        help='Pfad der PDF-Datei')
    parser.add_argument('--timeout', type=float, default=10.0,
                        help='Sekunden warten auf Karte und Bericht')
    parser.add_argument('--watch', action='store_true',
                        help='Bei Missionsende automatisch speichern')
    parser.add_argument('--author', default=os.environ.get('PV_REPORT_AUTHOR', ''),
                        help='Name im Feld "Inspector" (Standard: $PV_REPORT_AUTHOR, sonst leer)')
    args, _ = parser.parse_known_args()
    global REPORT_AUTHOR
    REPORT_AUTHOR = args.author
    if args.watch:
        fetch_from_ros(args.timeout, watch=True)
        return 0

    map_msg, report_msg, context_msg = fetch_from_ros(args.timeout)
    return save_report(map_msg, report_msg, context_msg, args.output)


def save_report(map_msg, report_msg, context_msg, output):
    """Convert ROS messages to the rendering format and write the requested PDF."""
    if map_msg is None:
        print('Fehler: keine Modulkarte auf /pv/modules/map. Läuft pv_perception?')
        return 1
    if not map_msg.modules:
        print('Fehler: die Modulkarte ist leer, es gibt nichts darzustellen.')
        return 1

    modules = []
    for m in map_msg.modules:
        p, q = m.pose.pose.position, m.pose.pose.orientation
        modules.append({'id': m.id, 'x': p.x, 'y': p.y, 'z': p.z,
                        'q': (q.x, q.y, q.z, q.w), 'width': m.width_m, 'height': m.height_m})

    measurements = {}
    report_revision = '–'
    if report_msg is None:
        print('Warnung: kein Thermalbericht empfangen, alle Module gelten als nicht gemessen.')
    else:
        report_revision = report_msg.module_map_revision
        if list(report_msg.mission_id.uuid) != list(map_msg.mission_id.uuid):
            print('Fehler: Bericht und Karte gehören zu verschiedenen Missionen.')
            return 1
        if report_msg.module_map_revision != map_msg.revision:
            print('Fehler: der Bericht bezieht sich auf eine andere Kartenrevision.')
            return 1
        for e in report_msg.measurements:
            measurements[e.module_id] = {
                'state': e.state, 'mean': e.mean_temperature_c, 'max': e.max_temperature_c,
                'pixels': e.valid_pixel_count, 'reason': e.reason}

    meta = {
        'house_id': (context_msg.house_id if context_msg is not None and
                     list(context_msg.mission_id.uuid) == list(map_msg.mission_id.uuid)
                     else 'unknown'),
        'mission_id': uuid_text(list(map_msg.mission_id.uuid)),
        'map_revision': map_msg.revision,
        'report_revision': report_revision,
        'frozen': map_msg.frozen,
        'created': datetime.now().strftime('%Y-%m-%d %H:%M'),
        'author': REPORT_AUTHOR,
    }
    os.makedirs(os.path.dirname(os.path.abspath(output)), exist_ok=True)
    temporary = f'{output}.{os.getpid()}.tmp'
    try:
        render_report(meta, modules, measurements, temporary)
        os.replace(temporary, output)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)
    print(f'Bericht gespeichert: {output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
