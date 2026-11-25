"""Builds docs/RL_Navigation_Erklaerung.pdf: figures from the simulator + code excerpts from the repo."""

import ast
import csv
import math
import os
import textwrap
import time

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import FancyBboxPatch  # noqa: E402
from PIL import Image as PILImage  # noqa: E402

import watch  # noqa: E402
from rl_nav_sim import core  # noqa: E402
from rl_nav_sim.env import NavEnv  # noqa: E402
from rl_nav_sim.util import env_config, evaluate, heading_policy, map_paths, run_episode  # noqa: E402

D = f'{core.SAFE_DIST:.2f}'.replace('.', ',')        # the rule distance as German text, e.g. 0,20


def de(x, digits=1):
    return f'{x:.{digits}f}'.replace('.', ',')


def pct(x):
    return de(100 * x) + ' %'

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
FIG = os.path.join(REPO, 'docs', 'bilder')
os.makedirs(FIG, exist_ok=True)
RUN = os.path.join(HERE, 'runs', 'gehege_ppo_seed0')
NAVY, ORANGE, GREEN, GREY = '#172033', '#E58E4B', '#1F7A4F', '#6B7489'


# ----------------------------------------------------------------- figures
def fig_flow():
    fig, ax = plt.subplots(figsize=(10, 5.9))
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 59)
    ax.axis('off')

    def box(x, y, w, h, text, fc='#FFFDF8', tc=NAVY, ec='#8a8f9c', fs=9):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.3,rounding_size=1.2',
                                    fc=fc, ec=ec, lw=1.2))
        ax.text(x + w / 2, y + h / 2, text, ha='center', va='center', fontsize=fs, color=tc,
                linespacing=1.35)

    def arrow(p, q, text=None, dy=1.3, style='-|>', ls='-', color='#46506A'):
        ax.annotate('', xy=q, xytext=p, arrowprops=dict(arrowstyle=style, color=color, lw=1.4, ls=ls))
        if text:
            ax.text((p[0] + q[0]) / 2, (p[1] + q[1]) / 2 + dy, text, ha='center', va='center',
                    fontsize=7.5, color=color)

    ax.text(1, 56.5, 'Training am PC (reines Python, ohne ROS)', fontsize=10.5, weight='bold', color=NAVY)
    box(2, 40, 24, 11, 'NavEnv\nrl_nav_sim/env.py\n2D-Simulator')
    box(38, 40, 22, 11, 'PPO\ntrain.py\n(Stable-Baselines3)')
    box(72, 40, 24, 11, 'policy.npz\nexport_policy.py\nGewichte als numpy')
    arrow((26, 48), (38, 48), 'Beobachtung, Belohnung')
    arrow((38, 43), (26, 43), 'Aktion (v, ω)', dy=-1.5)
    arrow((60, 45.5), (72, 45.5), 'gelerntes Netz')

    box(4, 25, 56, 8, f'core.py: Beobachtung · Aktion · {D}-m-Regel · NumpyPolicy\n'
        'eine Datei, die Simulator UND Roboter importieren', fc='#FBE3CF', ec=ORANGE)
    arrow((14, 40), (16, 33.6), None, ls='--', color=ORANGE)
    arrow((50, 15.4), (46, 24.6), None, ls='--', color=ORANGE)
    ax.text(17, 36.3, 'importiert', fontsize=7.5, color='#B4571A')
    ax.text(49.5, 19.5, 'importiert', fontsize=7.5, color='#B4571A')

    ax.text(1, 19.5, 'Am Roboter (ROS 2, Nav2)', fontsize=10.5, weight='bold', color=NAVY)
    box(2, 4, 13, 11, 'go_to /\nwaypoints\nZiel A → B')
    box(20, 4, 16, 11, 'Nav2\nKarte · AMCL\nPlaner')
    box(42, 4, 20, 11, 'rl_controller.py\n+ policy.npz\n10 Hz', fc=NAVY, tc='#F6F3EC', ec=NAVY)
    box(68, 4, 13, 11, 'velocity_\nsmoother')
    box(86, 4, 12, 11, 'Create3')
    arrow((15, 9.5), (20, 9.5))
    arrow((36, 9.5), (42, 9.5), '/plan')
    arrow((62, 9.5), (68, 9.5), 'cmd_vel_nav', dy=7.3)
    arrow((81, 9.5), (86, 9.5))
    ax.text(83.5, 16.8, '/Robi2/cmd_vel', fontsize=7.5, color='#46506A', ha='center')
    ax.text(52, 1.3, '/scan (Lidar) · TF map → base_link (AMCL)', fontsize=7.5, color='#46506A', ha='center')
    arrow((84, 39.6), (60, 15.4), None)
    ax.text(75, 26, 'wird ins ROS-Paket\nkopiert', fontsize=7.5, color='#46506A')
    fig.savefig(os.path.join(FIG, 'flow.png'), dpi=170, bbox_inches='tight', facecolor='white')
    plt.close(fig)


def fig_map():
    import yaml
    with open(os.path.join(HERE, 'maps', 'gehege.yaml')) as f:
        info = yaml.safe_load(f)
    img = plt.imread(os.path.join(HERE, 'maps', info['image']))
    h, w = img.shape[:2]
    res, (ox, oy) = info['resolution'], info['origin'][:2]
    fig, ax = plt.subplots(figsize=(4.6, 4.6))
    ax.imshow(img, cmap='gray', extent=[ox, ox + w * res, oy, oy + h * res])
    ax.plot(0, 0, '+', color='#d93636', ms=14, mew=2)
    ax.text(0.04, 0.04, '(0, 0) = Start', color='#d93636', fontsize=9)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.grid(alpha=0.3)
    fig.savefig(os.path.join(FIG, 'map.png'), dpi=170, bbox_inches='tight', facecolor='white')
    plt.close(fig)


def simulate(env, policy, seed):
    obs, _ = env.reset(seed=seed)
    done, info = False, {}
    while not done:
        obs, _, term, trunc, info = env.step(policy(obs))
        done = term or trunc
    return info['outcome'], env.steps, env.blocked_steps


def fig_sim(cfg, trained, untrained):
    env = NavEnv(cfg)
    # trained: a long drive around an object in the generated enclosure
    for seed in range(7000, 7400):
        outcome, steps, blocked = simulate(env, trained, seed)
        if env.map_index == 0 and outcome == 'goal' and steps >= 85 and blocked == 0:
            break
    fig = plt.figure(figsize=(9.2, 5.4), facecolor='white')
    ax = fig.add_axes([0.02, 0.03, 0.58, 0.94])
    scene = watch.Scene(ax, NavEnv(cfg), plt)
    scene.set_policy(trained, '')
    scene.start(seed)
    for _ in range(int(steps * 0.5)):
        scene.step()
    ax.set_title('')
    scene.hud.set_text('')
    e = scene.env
    i = 3
    a = scene.centers[i] + e.yaw
    d = min(e.bins[i], core.MAX_RANGE)
    obst = min(e.obstacles, key=lambda o: math.hypot(o[0] - e.x, o[1] - e.y))
    labels = [
        ('Ziel', e.goal),
        ('Hindernis (nicht in der Karte)', obst[:2]),
        (f'{D}-m-Zone, ±45° nach vorne\ngrün = frei', (e.x + 0.75 * core.SAFE_DIST * math.cos(e.yaw), e.y + 0.75 * core.SAFE_DIST * math.sin(e.yaw))),
        ('Create3, Ø 35 cm\nweißer Strich = Fahrtrichtung', (e.x, e.y)),
        ('gefahrene Bahn', tuple(np.array(e.path)[len(e.path) // 3])),
        ('Lidar-Sektor (einer von 24)', (e.x + 0.6 * d * math.cos(a), e.y + 0.6 * d * math.sin(a))),
    ]
    labels.sort(key=lambda item: -item[1][1])
    for k, (text, xy) in enumerate(labels):
        ax.annotate(text, xy=xy, xytext=(1.06, 0.93 - k * 0.165), textcoords='axes fraction',
                    fontsize=9.5, color=NAVY, va='center',
                    arrowprops=dict(arrowstyle='-', color='#46506A', lw=1.0,
                                    connectionstyle='arc3,rad=0'))
    fig.savefig(os.path.join(FIG, 'sim.png'), dpi=170, facecolor='white')
    plt.close(fig)

    # untrained: standing in front of something, wedge red
    fig, axes = plt.subplots(1, 2, figsize=(9.2, 4.7), facecolor='white')
    scene = watch.Scene(axes[0], NavEnv(cfg), plt)
    scene.set_policy(trained, '')
    scene.start(seed)
    for _ in range(int(steps * 0.3)):
        scene.step()
    axes[0].set_title('Frei: der Keil ist grün, die Policy darf fahren', fontsize=10, color=NAVY)
    scene.hud.set_text(f'v = {scene.env.v:.2f} m/s')
    for s in range(7000, 7400):
        scene2 = watch.Scene(axes[1], NavEnv(cfg), plt)
        scene2.set_policy(untrained, '')
        scene2.start(s)
        if scene2.env.map_index != 0:
            continue
        for _ in range(120):
            scene2.step()
            if scene2.done:
                break
        if not scene2.done and core.front_min(scene2.env.bins) < core.SAFE_DIST:
            break
    axes[1].set_title('Zu nah: der Keil ist rot, v wird auf 0 gesetzt', fontsize=10, color='#C22B2B')
    scene2.hud.set_text(f'vorne {core.front_min(scene2.env.bins):.2f} m < {core.SAFE_DIST:.2f} m  →  bremst auf v = 0, nur drehen')
    fig.subplots_adjust(left=0.02, right=0.98, top=0.92, bottom=0.08, wspace=0.06)
    fig.savefig(os.path.join(FIG, 'rule.png'), dpi=170, facecolor='white')
    plt.close(fig)


def fig_curve():
    rows = watch.read_progress(RUN)
    x = [r['steps'] / 1e6 for r in rows]
    fig, ax = plt.subplots(figsize=(8.6, 3.7))
    ax.plot(x, [100 * r['goal'] for r in rows], '-o', ms=3, lw=2.4, color=GREEN, label='Ziel erreicht')
    ax.plot(x, [100 * r['timeout'] for r in rows], '-o', ms=3, lw=2, color=ORANGE, label='hängen geblieben (Zeit abgelaufen)')
    ax.plot(x, [100 * r['collision'] for r in rows], '--o', ms=3, lw=1.8, color='#8E2B2B', label='Kollision')
    ax.set_xlabel('Trainingsschritte (Millionen)')
    ax.set_ylabel('% von 100 Testfahrten')
    ax.set_ylim(-3, 103)
    ax.grid(alpha=0.25)
    ax.legend(frameon=False, loc='center right')
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    fig.savefig(os.path.join(FIG, 'curve.png'), dpi=170, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    return rows


# ------------------------------------------------------------ code excerpts
def excerpt(rel_path, name=None, start=None, end=None):
    """(code, first line, last line) of a function / class / marked block, read from the repo."""
    with open(os.path.join(REPO, rel_path)) as f:
        text = f.read()
    lines = text.split('\n')
    if name:
        node = ast.parse(text)
        for part in name.split('.'):
            node = next(n for n in ast.iter_child_nodes(node)
                        if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name == part)
        a, b = node.lineno, node.end_lineno
    else:
        a = next(i for i, line in enumerate(lines) if start in line) + 1
        b = next(i for i, line in enumerate(lines) if i >= a - 1 and end in line) + 1
    return textwrap.dedent('\n'.join(lines[a - 1:b])), a, b


# --------------------------------------------------------------------- pdf
def build_pdf(rows, stats, simcfg, traincfg):
    from reportlab.lib import colors
    from reportlab.lib.pagesizes import A4
    from reportlab.lib.styles import ParagraphStyle
    from reportlab.lib.units import mm
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    from reportlab.platypus import (Image, KeepTogether, PageBreak, Paragraph, SimpleDocTemplate,
                                    Spacer, Table, TableStyle, XPreformatted)

    fonts = os.path.join(matplotlib.get_data_path(), 'fonts', 'ttf')
    for name, file in (('DJ', 'DejaVuSans.ttf'), ('DJ-B', 'DejaVuSans-Bold.ttf'),
                       ('DJ-I', 'DejaVuSans-Oblique.ttf'), ('DJM', 'DejaVuSansMono.ttf'),
                       ('DJM-B', 'DejaVuSansMono-Bold.ttf')):
        pdfmetrics.registerFont(TTFont(name, os.path.join(fonts, file)))
    pdfmetrics.registerFontFamily('DJ', normal='DJ', bold='DJ-B', italic='DJ-I', boldItalic='DJ-B')

    navy, soft, line = colors.HexColor(NAVY), colors.HexColor('#46506A'), colors.HexColor('#DDD6C6')
    accent = colors.HexColor('#B4571A')
    body = ParagraphStyle('body', fontName='DJ', fontSize=9.6, leading=14, textColor=navy, spaceAfter=6)
    small = ParagraphStyle('small', parent=body, fontSize=8.2, leading=11.5, textColor=soft)
    h1 = ParagraphStyle('h1', fontName='DJ-B', fontSize=17, leading=21, textColor=navy,
                        spaceBefore=6, spaceAfter=8, keepWithNext=1)
    h2 = ParagraphStyle('h2', fontName='DJ-B', fontSize=11.5, leading=15, textColor=accent,
                        spaceBefore=8, spaceAfter=4, keepWithNext=1)
    title = ParagraphStyle('title', fontName='DJ-B', fontSize=27, leading=32, textColor=navy)
    code_style = ParagraphStyle('code', fontName='DJM', fontSize=7, leading=8.9, textColor=navy,
                                backColor=colors.HexColor('#F4F1EA'), borderPadding=6,
                                leftIndent=6, rightIndent=6, spaceBefore=6, spaceAfter=10)
    cap = ParagraphStyle('cap', fontName='DJM-B', fontSize=7.4, leading=10, textColor=soft, spaceBefore=6,
                         spaceAfter=5, keepWithNext=1)
    cell = ParagraphStyle('cell', parent=body, fontSize=8.6, leading=11.5, spaceAfter=0)
    cell_b = ParagraphStyle('cellb', parent=cell, fontName='DJ-B')
    cell_h = ParagraphStyle('cellh', parent=cell_b, textColor=colors.white)
    width = A4[0] - 36 * mm
    story = []
    pol, base, untrained = stats['policy'], stats['heading'], stats['untrained']
    steps, minutes = rows[-1]['steps'], rows[-1]['minutes']
    radius = simcfg['robot_radius']

    def P(text, style=body):
        story.append(Paragraph(text, style))

    def bullets(items):
        for item in items:
            story.append(Paragraph('• ' + item, ParagraphStyle('b', parent=body, leftIndent=12,
                                                               firstLineIndent=-9, spaceAfter=2)))
        story.append(Spacer(1, 4))

    def code(rel_path, name=None, start=None, end=None, note=''):
        text, a, b = excerpt(rel_path, name, start, end)
        label = f'{rel_path} · Zeilen {a}–{b}' + (f' · {note}' if note else '')
        raw_code(label, text)

    def raw_code(label, text):
        safe = text.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
        story.append(Paragraph(label, cap))
        story.append(XPreformatted(safe, code_style))

    def image(file, frac=1.0, caption=None):
        path = file if os.path.isabs(file) else os.path.join(FIG, file)
        w, h = PILImage.open(path).size
        items = [Image(path, width=width * frac, height=width * frac * h / w)]
        if caption:
            items.append(Paragraph(caption, small))
        items.append(Spacer(1, 6))
        story.append(KeepTogether(items))

    def table(data, widths, highlight=None):
        rows_ = [[Paragraph(c, cell_h) for c in data[0]]]
        for r in data[1:]:
            rows_.append([Paragraph(c, cell_b if k == 0 else cell) for k, c in enumerate(r)])
        t = Table(rows_, colWidths=[width * w for w in widths], repeatRows=1)
        style = [('BACKGROUND', (0, 0), (-1, 0), navy), ('VALIGN', (0, 0), (-1, -1), 'TOP'),
                 ('LINEBELOW', (0, 0), (-1, -1), 0.5, line), ('TOPPADDING', (0, 0), (-1, -1), 4),
                 ('BOTTOMPADDING', (0, 0), (-1, -1), 4)]
        if highlight is not None:
            style.append(('BACKGROUND', (0, highlight), (-1, highlight), colors.HexColor('#DDEFE4')))
        t.setStyle(TableStyle(style))
        story.append(t)
        story.append(Spacer(1, 10))

    mono = lambda s: f'<font name="DJM" size="8.6">{s}</font>'  # noqa: E731

    # ---- title
    story.append(Spacer(1, 40))
    P('RL-NAVIGATION · MEILENSTEIN 2', ParagraphStyle('eb', fontName='DJ-B', fontSize=9, textColor=accent,
                                                      leading=12, spaceAfter=10))
    P('Wie der RL-Code funktioniert', title)
    story.append(Spacer(1, 10))
    P('Create3 im 1,6-m-Gehege: vom Lidar-Messwert bis zum Fahrbefehl, mit Bildern aus dem '
      'Simulator und den wichtigsten Code-Stellen aus dem Repository.',
      ParagraphStyle('sub', parent=body, fontSize=12, leading=17, textColor=soft))
    story.append(Spacer(1, 6))
    P(f'Stand {time.strftime("%d.%m.%Y")} · Repository {mono("rl_navigation")}, Branch {mono(branch())} · '
      'Alle Code-Ausschnitte sind unverändert aus den Dateien übernommen, mit Zeilennummern.', small)
    story.append(Spacer(1, 14))
    image('sim.png', 1.0, 'Abbildung 1: Der Simulator. Die trainierte Policy fährt um ein Hindernis herum zum Ziel.')

    P('Das Wichtigste in Kürze', h2)
    bullets([
        'Eine <b>Policy</b> (kleines neuronales Netz) bekommt 29 Zahlen aus Lidar, Ziel und eigener '
        'Bewegung und gibt zwei Zahlen aus: Geschwindigkeit v und Drehrate ω.',
        f'Eine feste <b>Sicherheitsregel</b> gilt immer: Misst der Lidar vorne (±45°) weniger als {D} m, '
        'bremst der Roboter auf v = 0. Er kann dann nur noch drehen.',
        f'Gelernt wird mit <b>PPO</b> in einem eigenen 2D-Simulator: {de(steps / 1e6)} Mio. Schritte in '
        f'{minutes:.0f} Minuten.',
        f'Ergebnis im Simulator (500 Testfahrten, 2 Hindernisse): <b>{pct(pol["goal"])} Ziele</b>, '
        f'{pct(pol["collision"])} Kollisionen. Einfache Baseline: {pct(base["goal"])} Ziele.',
        f'Dieselbe Datei {mono("core.py")} rechnet Beobachtung, Aktion und Regel im Simulator und am Roboter. '
        'So können die beiden nicht auseinanderlaufen.',
        'Am echten Roboter ist die Policy noch nicht getestet.',
    ])
    story.append(PageBreak())

    # ---- 1 files
    P('1 · Welche Datei macht was', h1)
    P('Der Code besteht aus zwei Teilen: dem Training (reines Python, läuft ohne ROS) und dem '
      'ROS-Paket für den Roboter. Verbunden sind sie über eine einzige gemeinsame Datei.')
    table([
        ['Datei', 'Aufgabe'],
        ['imdl_nav_ws/src/imdl_rl_nav/ imdl_rl_nav/core.py',
         'Die gemeinsame Sprache: Was die Policy sieht (Beobachtung), was ihre Ausgabe bedeutet (Aktion), '
         f'die {D}-m-Regel und die Klasse, die das Netz mit numpy ausrechnet.'],
        ['…/imdl_rl_nav/rl_controller.py',
         'ROS-Node am Roboter: liest /scan, den Nav2-Pfad und die Pose, fragt die Policy und sendet Fahrbefehle.'],
        ['…/imdl_rl_nav/policies/policy.npz', 'Die trainierten Gewichte, die der Node lädt.'],
        ['imdl_nav_ws/src/imdl_nav/launch/ navigation.launch.py',
         'Startet Nav2. Mit controller:=rl zusätzlich den rl_controller; Nav2s eigener Regler wird dann umgeleitet.'],
        ['training/rl_nav_sim/env.py',
         'Der 2D-Simulator als Gymnasium-Umgebung: Roboter, Lidar, zufällige Hindernisse, Belohnung.'],
        ['training/rl_nav_sim/grid_map.py', 'Karte laden (SLAM-Karte oder erzeugtes Gehege), Lidar-Strahlen berechnen.'],
        ['training/rl_nav_sim/util.py', 'Hilfen: Config laden, Baseline-Policy, Testfahrten auswerten.'],
        ['training/configs/gehege.yaml', 'Alle Einstellungen eines Trainingslaufs (Karte, Hindernisse, PPO).'],
        ['training/train.py', 'Training mit PPO, schreibt Lernfortschritt und Zwischenstände.'],
        ['training/export_policy.py', 'Wandelt das trainierte Netz in policy.npz um.'],
        ['training/eval.py', 'Wertet eine Policy auf festen Testfahrten aus.'],
        ['training/watch.py', 'Live-Fenster: Roboter fahren sehen, Lernkurve, Vorher/Nachher-Vergleich.'],
    ], [0.38, 0.62])
    image('flow.png', 1.0, 'Abbildung 2: Oben das Training, unten der Roboter. core.py wird von beiden Seiten importiert.')
    P(f'Der Import funktioniert so: {mono("training/rl_nav_sim/__init__.py")} hängt den Ordner des '
      'ROS-Pakets an den Python-Suchpfad und importiert von dort. Es gibt also nur eine Kopie von '
      f'{mono("core.py")}.')
    code('training/rl_nav_sim/__init__.py', start='_PKG = os.path.join', end='from imdl_rl_nav import core')
    story.append(PageBreak())

    # ---- 2 core
    P('2 · core.py: was die Policy sieht und was sie tut', h1)
    P('2.1 Grenzen und Größen', h2)
    P('Die Fahrgrenzen sind dieselben wie in der Nav2-Konfiguration. SPEC wird in jede policy.npz '
      'geschrieben. Passt eine geladene Policy nicht zu den aktuellen Werten, bricht das Laden mit '
      'einer Fehlermeldung ab.')
    code('imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/core.py', start='# Robot limits', end="'safe_dist': SAFE_DIST")

    P('2.2 Die Beobachtung: 29 Zahlen', h2)
    P('Der RPLidar liefert pro Umdrehung mehrere hundert Messwerte. Die Policy bekommt davon nur '
      '24 Zahlen: Der Kreis um den Roboter wird in 24 Sektoren von je 15° geteilt, und pro Sektor '
      'zählt der nächste Messwert. Sektor 0 beginnt hinter dem Roboter, die Sektoren 11 und 12 liegen '
      'direkt vorne.')
    code('imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/core.py', 'scan_to_bins')
    P('Dazu kommt das Ziel, vom Roboter aus gesehen (Entfernung und Winkel), und die eigene aktuelle '
      'Bewegung. Alles wird auf etwa −1 bis 1 skaliert, damit das Netz gut damit rechnen kann.')
    code('imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/core.py', 'goal_in_robot_frame')
    code('imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/core.py', 'build_obs')
    table([
        ['Index', 'Inhalt', 'Skalierung'],
        ['0–23', 'Lidar: nächster Messwert je 15°-Sektor', 'geteilt durch 2,0 m, also 0…1'],
        ['24', 'Entfernung zum Ziel', 'geteilt durch 2,0 m, höchstens 1'],
        ['25, 26', 'Winkel zum Ziel als Sinus und Kosinus', '−1…1'],
        ['27', 'aktuelle Geschwindigkeit v', f'geteilt durch {de(core.V_MAX, 2)} m/s'],
        ['28', 'aktuelle Drehrate ω', f'geteilt durch {de(core.W_MAX)} rad/s'],
    ], [0.14, 0.5, 0.36])
    P('Der Winkel wird als Sinus und Kosinus übergeben, weil ein Winkel bei ±180° springt. Sinus und '
      'Kosinus springen nicht.', small)

    P('2.3 Die Aktion: 2 Zahlen', h2)
    P(f'Das Netz gibt zwei Werte zwischen −1 und 1 aus. Der erste wird auf 0 bis {de(core.V_MAX, 2)} m/s '
      f'umgerechnet (rückwärts gibt es nicht), der zweite auf ±{de(core.W_MAX)} rad/s. Danach wird die '
      'Beschleunigung begrenzt, '
      'genau wie es der velocity_smoother von Nav2 tut.')
    code('imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/core.py', 'action_to_cmd')
    code('imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/core.py', 'limit_accel')

    P(f'2.4 Die {D}-m-Regel', h2)
    P('Die Regel ist bewusst kein Teil des Netzes, sondern fester Code hinter dem Netz. Sie schaut auf '
      f'die sechs vorderen Sektoren (±45°). Ist dort ein Messwert kleiner als {D} m, wird die '
      'Vorwärtsgeschwindigkeit auf 0 gesetzt. Drehen bleibt erlaubt. Am Roboter bremst der '
      f'velocity_smoother danach mit {de(core.DEC_V, 2)} m/s² auf 0 herunter; der Simulator macht das genauso.')
    code('imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/core.py', 'front_min')
    code('imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/core.py', 'apply_safety')
    image('rule.png', 1.0, 'Abbildung 3: Links freie Fahrt. Rechts steht die untrainierte Policy vor einem Hindernis: '
          'Der Keil ist rot, vorwärts geht nichts mehr.')
    gap = core.SAFE_DIST - radius
    brake = core.V_MAX ** 2 / (2 * core.DEC_V)
    side = core.SAFE_DIST * math.sin(math.radians(45))
    text = (f'Was {D} m bedeuten: Der Lidar sitzt in der Mitte, der Roboter hat {de(100 * radius)} cm Radius. '
            f'Es bleiben also {de(100 * gap)} cm zwischen Stoßstange und Hindernis. Aus voller Fahrt '
            f'({de(core.V_MAX, 2)} m/s) braucht der Roboter {de(100 * brake)} cm zum Anhalten, dazu kommt bis zu eine '
            'Lidar-Umdrehung (0,1 s) Verzögerung. ')
    if brake > gap:
        text += ('Die Regel allein verhindert also keine Berührung: Die Policy muss vor Hindernissen '
                 'rechtzeitig langsamer werden, und genau das bildet der Simulator ab. ')
    text += f'Seitlich deckt der Keil {D} · sin 45° = {de(100 * side)} cm ab'
    text += (', weniger als der Roboterradius. In Kurven kann der Roboter ein Hindernis deshalb '
             'auch seitlich streifen.' if side < radius else '.')
    P(text)
    story.append(PageBreak())

    # ---- 3 simulator
    P('3 · Der Simulator: env.py', h1)
    P(f'Der Simulator ist eine Gymnasium-Umgebung (Klasse {mono("NavEnv")}). Er kennt zwei Funktionen: '
      f'{mono("reset()")} baut eine neue Fahrt auf, {mono("step(action)")} rechnet 0,1 Sekunden weiter. '
      'Er ist absichtlich einfach gehalten: ein Kreis als Roboter auf einer Rasterkarte. Dafür schafft '
      'er auf dem Laptop rund 1000 Schritte pro Sekunde.')

    P('3.1 Eine Fahrt aufbauen', h2)
    code('training/rl_nav_sim/env.py', 'NavEnv.reset')
    P(f'{mono("_try_layout")} würfelt Start, Ziel und Hindernisse und prüft, ob das Ergebnis brauchbar ist:')
    bullets([
        f'Start und Ziel liegen mindestens {de(radius + simcfg["start_clearance"], 3)} m von jeder Wand entfernt '
        f'(Roboterradius + {de(simcfg["start_clearance"], 2)} m). Eure Bodenmarkierungen liegen 0,27 m davor.',
        'Vor dem Aufstellen der Hindernisse ist die gerade Linie vom Start zum Ziel frei.',
        'Es werden immer genau 2 Hindernisse gesetzt, Radius 8 bis 12,5 cm. Sie überlappen sich nicht '
        'und stehen nicht auf Start oder Ziel.',
        'In 60 % der Fahrten wird das erste Hindernis gezielt zwischen Start und Ziel gestellt.',
        'Zum Schluss wird geprüft, ob es noch einen Weg gibt, der breit genug ist. Wenn nicht, wird neu gewürfelt.',
    ])
    P('Die Karte ist zufällig das erzeugte 1,6-m-Gehege (doppelt so oft) oder die echte SLAM-Karte.')
    image('map.png', 0.5, 'Abbildung 4: Die echte Karte gehege aus dem SLAM-Lauf. Weiß = frei, schwarz = Wand, '
          'grau = unbekannt. Sie liegt als Kopie in training/maps/.')

    P('3.2 Der simulierte Lidar', h2)
    P('Pro Sektor werden 3 Strahlen in die Karte geschickt, also 72 insgesamt. Auf die Entfernungen '
      'kommt Messrauschen (1 cm), und 2 % der Strahlen fallen ganz aus. So lernt die Policy, mit '
      'unsauberen Daten umzugehen, wie sie der echte Lidar liefert.')
    code('training/rl_nav_sim/env.py', 'NavEnv._scan')

    P('3.3 Ein Zeitschritt', h2)
    P('Hier läuft alles zusammen. Die Reihenfolge ist dieselbe wie später im ROS-Node: Aktion '
      'umrechnen, Beschleunigung begrenzen, Sicherheitsregel anwenden, bewegen, Belohnung berechnen. '
      f'Greift die Regel, bremst der Roboter wie der echte mit {de(core.DEC_V, 2)} m/s², statt sofort zu stehen.')
    code('training/rl_nav_sim/env.py', 'NavEnv.step')

    P('3.4 Die Belohnung', h2)
    P('Die Policy weiß nicht, was „gut“ ist. Sie bekommt nach jedem Schritt eine Zahl und versucht, '
      'die Summe über die ganze Fahrt groß zu machen. Die Zahlen legen wir fest:')
    code('training/rl_nav_sim/env.py', start="'reward': {'progress': 10.0,", end="'turn': -0.01}")
    rw = simcfg['reward']
    table([
        ['Ereignis', 'Belohnung', 'Was daraus folgt'],
        ['1 m näher ans Ziel', '+10', 'Richtung Ziel fahren'],
        ['Ziel erreicht (näher als 10 cm)', '+10', 'wirklich ankommen'],
        ['Kollision', de(rw['collision'], 0).replace('-', '−') + ', Fahrt endet', 'nichts berühren'],
        [f'Schritt mit Hindernis vorne näher als {D} m', '−0,05', 'früh ausweichen, nicht davor stehen'],
        ['jeder Zeitschritt', de(rw['step'], 2).replace('-', '−'), 'schnell fahren'],
        ['volle Drehrate', '−0,01', 'ruhig fahren'],
    ], [0.46, 0.2, 0.34])
    P('Eine Fahrt endet bei Ziel, Kollision oder nach 400 Schritten (40 Sekunden). Die Zeitkosten '
      f'einer ganzen Fahrt ({de(400 * rw["step"], 0).replace("-", "−")}) sind kleiner als die Strafe für eine '
      'Kollision: Absichtlich anzustoßen lohnt sich also nie, schnell anzukommen schon.', small)
    story.append(PageBreak())

    # ---- 4 training
    P('4 · Das Training: train.py', h1)
    n_envs, n_steps = traincfg['n_envs'], traincfg['ppo']['n_steps']
    batch = n_envs * n_steps
    P(f'PPO (Proximal Policy Optimization) lernt in einer Schleife. {n_envs} Simulatoren fahren gleichzeitig '
      f'mit der aktuellen Policy und sammeln je {n_steps} Schritte. Aus diesen {batch:,} Schritten '.replace(',', '.')
      + 'berechnet PPO, welche Aktionen besser liefen als erwartet, und verschiebt die Gewichte des Netzes '
      f'ein kleines Stück in diese Richtung. Das wiederholt sich etwa {steps / batch:.0f}-mal, bis '
      f'{de(steps / 1e6)} Mio. Schritte erreicht sind.')
    P('4.1 Die Einstellungen', h2)
    with open(os.path.join(HERE, 'configs', 'gehege.yaml')) as f:
        raw_code('training/configs/gehege.yaml · ganze Datei', f.read().rstrip())
    P('4.2 Umgebungen und PPO anlegen', h2)
    code('training/train.py', start='    vec_cls = SubprocVecEnv', end='reset_num_timesteps=not args.init)')
    P(f'{mono("MlpPolicy")} ist ein Netz aus voll verbundenen Schichten. Über {mono("net_arch: [128, 128]")} '
      'bekommt es zwei Schichten mit je 128 Neuronen.')
    P('4.3 Den Fortschritt messen', h2)
    P('Alle 100.000 Schritte wird das Training kurz angehalten. Die aktuelle Policy wird als '
      '.npz gespeichert und auf 100 festen Testfahrten geprüft. Diese Fahrten haben eigene Startzahlen '
      'und kommen im Training nicht vor. Das Ergebnis landet in progress.csv, daraus entsteht die Lernkurve.')
    code('training/train.py', 'ProgressCallback.checkpoint')
    code('training/rl_nav_sim/util.py', 'evaluate')
    story.append(PageBreak())

    # ---- 5 export + robot
    P('5 · Vom Training zum Roboter', h1)
    P('5.1 Das Netz exportieren', h2)
    P('Auf dem Roboter-PC soll kein PyTorch nötig sein. Deshalb werden nur die Gewichtsmatrizen des '
      'Netzes herausgezogen und zusammen mit SPEC in eine .npz-Datei geschrieben.')
    code('training/export_policy.py', 'export')
    P('5.2 Das Netz mit numpy ausrechnen', h2)
    P('Ein Netz ausrechnen heißt: Matrix mal Vektor, Aktivierungsfunktion, und das pro Schicht. Mehr '
      'ist es nicht. Die Klasse prüft beim Laden außerdem, ob die Policy zum aktuellen core.py passt.')
    code('imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/core.py', 'NumpyPolicy')
    P('Ein Test stellt sicher, dass diese numpy-Version exakt dasselbe ausgibt wie das Original in '
      f'Stable-Baselines3 ({mono("tests/test_training.py")}, {mono("test_export_matches_sb3")}).', small)

    P('5.3 Der ROS-Node: rl_controller.py', h2)
    P(f'Gestartet wird der Node von {mono("navigation.launch.py")} mit {mono("controller:=rl")}. '
      'Nav2 läuft dabei unverändert weiter, auch sein eigener Regler. Dessen Fahrbefehle werden aber '
      f'auf das Topic {mono("cmd_vel_rpp")} umgeleitet und nicht an den Roboter geschickt. Der '
      'rl_controller benutzt sie nur als Signal: Solange dort Nachrichten kommen, folgt Nav2 gerade '
      'einem Pfad, und der Node darf fahren.')
    P('Am Roboter ist das Ziel der Policy nicht das Endziel, sondern ein Punkt 0,6 m voraus auf dem Pfad von Nav2:')
    code('imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/rl_controller.py', 'RLController.local_goal')
    P('Der Lidar muss nicht genau in der Mitte sitzen und nicht nach vorne zeigen. Der Node rechnet '
      'jeden Messpunkt über TF in das Roboter-Koordinatensystem um und bildet erst dann die Sektoren:')
    code('imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/rl_controller.py', 'RLController.scan_bins')
    P(f'Die Regelschleife läuft mit 10 Hz. Sie ruft dieselben Funktionen aus {mono("core.py")} auf wie '
      'der Simulator. Kurz vor dem Endziel übernimmt eine einfache Drehung auf die gewünschte Blickrichtung.')
    code('imdl_nav_ws/src/imdl_rl_nav/imdl_rl_nav/rl_controller.py', 'RLController.step')
    story.append(PageBreak())

    # ---- 6 results
    P('6 · Ergebnisse im Simulator', h1)
    image('curve.png', 0.95, 'Abbildung 5: Lernkurve von Seed 0. Jeder Punkt sind 100 feste Testfahrten.')
    first, last = rows[0], rows[-1]
    reach90 = next((r for r in rows if r['goal'] >= 0.9), None)
    stable = next((rows[i] for i in range(len(rows)) if all(r['goal'] >= 0.95 for r in rows[i:])), None)
    text = (f'Vor dem Training erreicht die Policy {100 * first["goal"]:.0f} % der Ziele. ')
    if reach90:
        text += (f'Nach {reach90["steps"]:,.0f} Schritten (etwa {reach90["minutes"]:.0f} Minuten) sind es '
                 f'{100 * reach90["goal"]:.0f} %. ').replace(',', '.')
    if stable:
        text += f'Ab {de(stable["steps"] / 1e6)} Mio. Schritten bleibt sie bei mindestens 95 %. '
    text += f'Am Ende des Laufs: {100 * last["goal"]:.0f} % Ziele, {100 * last["collision"]:.0f} % Kollisionen.'
    P(text)
    P('Abschließende Auswertung auf 500 Testfahrten mit je 2 Hindernissen:')

    def row(name, r):
        return [name, pct(r['goal']), pct(r['timeout']), pct(r['collision']), de(r['blocked']) + ' s']
    table([
        ['Wer fährt', 'Ziel erreicht', 'hängen geblieben', 'Kollision', 'blockiert pro Fahrt'],
        row('Untrainierte Policy (100 Fahrten)', untrained),
        row('Baseline: zum Ziel drehen, fahren', base),
        row('Trainierte Policy', pol),
    ], [0.36, 0.16, 0.18, 0.13, 0.17], highlight=3)
    table([
        ['Nur diese Karte (je 300 Fahrten)', 'Ziel erreicht', 'hängen geblieben', 'Kollision'],
        ['Erzeugtes 1,6-m-Gehege'] + [pct(stats['gehege'][k]) for k in ('goal', 'timeout', 'collision')],
        ['Echte SLAM-Karte gehege'] + [pct(stats['mymap'][k]) for k in ('goal', 'timeout', 'collision')],
    ], [0.43, 0.19, 0.21, 0.17])
    P('Vergleich der Trainingsläufe', h2)
    P('Drei Läufe mit je 3 Mio. Schritten und immer 2 Hindernissen. Jeder Lauf wurde mit seinen eigenen '
      'Einstellungen ausgewertet (500 Testfahrten), denn eine Policy passt nur zu der Regel und den '
      'Grenzen, mit denen sie trainiert wurde.')

    def run_time(name):
        r = watch.read_progress(os.path.join(HERE, 'runs', name))
        return de(r[-1]['time']) + ' s' if r else '–'
    runs = [
        # historical results of earlier runs (12.11. and 25.11.2026), measured with eval on 500 drives
        dict(name='Lauf 1', rule='0,34 m', v='0,18', w='0,9', dec='0,45', reward='−0,01 / −10',
             map='my_map (alt)', minutes='53', goal='97,0 %', timeout='1,6 %', coll='1,4 %',
             real='97,0 % / 2,3 %', base='42,4 %', time=run_time('gehege034_ppo_seed0')),
        dict(name='Lauf 2', rule='0,20 m', v='0,18', w='0,9', dec='0,45', reward='−0,02 / −15',
             map='my_map (alt)', minutes='39', goal='87,2 %', timeout='5,2 %', coll='7,6 %',
             real='79,7 % / 16,7 %', base='37,4 %', time=run_time('gehege020_ppo_seed0')),
        dict(name='Lauf 3 (aktuell)', rule=f'{D} m', v=de(core.V_MAX, 2), w=de(core.W_MAX),
             dec=de(core.DEC_V, 2), reward=f'{de(rw["step"], 2)} / {de(rw["collision"], 0)}'.replace('-', '−'),
             map='gehege (neu)', minutes=f'{minutes:.0f}', goal=pct(pol['goal']), timeout=pct(pol['timeout']),
             coll=pct(pol['collision']),
             real=f'{pct(stats["mymap"]["goal"])} / {pct(stats["mymap"]["collision"])}',
             base=pct(base['goal']), time=run_time('gehege_ppo_seed0')),
    ]
    rows_ = [['', *[r['name'] for r in runs]]]
    for label, key in (('Sicherheitsregel', 'rule'), ('Höchstgeschwindigkeit (m/s)', 'v'),
                       ('Drehrate (rad/s)', 'w'), ('Bremsen (m/s²)', 'dec'),
                       ('Belohnung: Zeitschritt / Kollision', 'reward'), ('Echte Karte im Training', 'map'),
                       ('Trainingszeit (min)', 'minutes'), ('Ziel erreicht', 'goal'),
                       ('hängen geblieben', 'timeout'), ('Kollision', 'coll'),
                       ('Nur echte Karte: Ziel / Kollision', 'real'), ('Baseline: Ziel erreicht', 'base'),
                       ('Fahrzeit bis zum Ziel', 'time')):
        rows_.append([label, *[r[key] for r in runs]])
    table(rows_, [0.31, 0.21, 0.21, 0.27])
    P('Lauf 2 zeigt, was 0,20 m kosten: Der Bremsweg (3,6 cm) war länger als der Abstand zur Stoßstange '
      '(2,5 cm), die Kollisionen stiegen auf 7,6 %. Lauf 3 hat mit 0,28 m wieder 10,5 cm Platz, bremst '
      'stärker und dreht schneller, und er trainiert auf der neuen Karte des echten Geheges. Die Fahrzeit '
      'ändert sich kaum: Sie ist durch Geschwindigkeit, Drehrate und das Drehen am Start begrenzt.', small)
    image('paths_policy.png', 0.78,
          'Abbildung 6: Die ersten 20 Testfahrten der trainierten Policy. Blauer Punkt = Start, grüner Stern = Ziel. '
          'Titel und Farbe der Bahn: „goal“ = Ziel erreicht, „timeout“ = hängen geblieben, „collision“ = Kollision.')
    image('paths_heading.png', 0.78,
          'Abbildung 7: Dieselben 20 Fahrten mit der einfachen Baseline. Steht ein Hindernis im Weg, bleibt sie stehen.')
    P('Was diese Zahlen nicht zeigen', h2)
    bullets([
        '<b>Echter Roboter:</b> Alles oben ist Simulation. Am Create3 bekommt die Policy Pfadpunkte von Nav2 '
        'statt des Endziels, und Nav2 plant schon um gesehene Hindernisse herum.',
        f'<b>Kollisionen:</b> {pct(pol["collision"])} der Fahrten enden mit Berührung. Bei {D} m Abstand '
        'reicht der Bremsweg nicht immer, und der Keil schaut nur nach vorne.',
        '<b>Nur ein Trainingslauf</b> (Seed 0) mit dieser Regel. Ein zweiter Seed würde zeigen, ob das '
        'Ergebnis reproduzierbar ist.',
    ])

    # ---- 7 commands
    P('7 · Selbst ausführen', h1)
    raw_code('Im Docker-Container (cd docker && ./run.sh), dann rl_cd', textwrap.dedent('''\
        python3 -m pytest tests                                   # 6 Tests, wenige Sekunden
        python3 train.py --config configs/gehege.yaml             # trainieren, ca. 55 min
        python3 train.py --config configs/gehege.yaml --seed 1    # zweiter Lauf mit anderem Seed

        rl_watch runs/gehege_ppo_seed0 --follow       # zweites Terminal: beim Lernen zusehen
        rl_watch runs/gehege_ppo_seed0 --compare      # untrainiert gegen trainiert

        python3 eval.py runs/gehege_ppo_seed0/policy.npz --config configs/gehege.yaml --episodes 500
        python3 eval.py heading --config configs/gehege.yaml --episodes 500        # Baseline'''))
    raw_code('Policy auf den Roboter bringen', textwrap.dedent('''\
        cp runs/gehege_ppo_seed0/policy.npz ../imdl_nav_ws/src/imdl_rl_nav/policies/policy.npz
        nav_build'''))
    raw_code('Fahren im Gehege (Bodenmarkierungen A, B, C, D, Mitte M)', textwrap.dedent('''\
        ros2 launch imdl_nav robot.launch.py      # Jetson
        gehege_start A                            # PC: Roboter steht auf A, Nase zur Mitte
        fahre B C D A                             # PC, zweites Terminal
        ros2 run imdl_nav gui                     # oder im Browser: http://127.0.0.1:8080'''))
    P('Die ganze Bedienung steht in docs/BEDIENUNG.md. Wer core.py ändert, muss neu trainieren: '
      'Alte policy.npz-Dateien werden dann beim Laden abgelehnt.', small)

    def footer(canvas, doc):
        canvas.saveState()
        canvas.setFont('DJ', 7.5)
        canvas.setFillColor(soft)
        canvas.drawString(18 * mm, 10 * mm, 'RL-Navigation mit dem Create3 · Wie der Code funktioniert')
        canvas.drawRightString(A4[0] - 18 * mm, 10 * mm, f'Seite {doc.page}')
        canvas.restoreState()

    out = os.path.join(REPO, 'docs', 'RL_Navigation_Erklaerung.pdf')
    doc = SimpleDocTemplate(out, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm,
                            topMargin=16 * mm, bottomMargin=18 * mm,
                            title='RL-Navigation mit dem Create3: Wie der Code funktioniert',
                            author='rl_navigation')
    doc.build(story, onFirstPage=footer, onLaterPages=footer)
    print('wrote', out)


def branch():
    import subprocess
    try:
        return subprocess.run(['git', '-C', REPO, 'rev-parse', '--abbrev-ref', 'HEAD'], capture_output=True,
                              text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return '?'


def evaluate_all(cfg, policy, untrained):
    """The numbers of section 6, on fixed test drives (same seeds as eval.py)."""
    from eval import plot
    env = NavEnv(cfg)
    stats = {'policy': evaluate(policy, env, 500, 1000), 'heading': evaluate(heading_policy, env, 500, 1000),
             'untrained': evaluate(untrained, env, 100, 1000)}
    for key, spec in (('gehege', 'arena:1.8x1.8'), ('mymap', 'maps/gehege.yaml')):
        single = {**cfg, 'map': map_paths(spec)}
        single.pop('map_weights', None)
        stats[key] = evaluate(policy, NavEnv(single), 300, 1000)
    for name, pol in (('policy', policy), ('heading', heading_policy)):
        episodes = []
        for ep in range(20):
            outcome = run_episode(env, pol, 1000 + ep)['outcome']
            episodes.append((env.map.copy(), env.path[0], env.goal, np.array(env.path), outcome))
        plot(episodes, os.path.join(FIG, f'paths_{name}.png'))
    return stats


def main():
    import yaml
    with open(os.path.join(HERE, 'configs', 'gehege.yaml')) as f:
        traincfg = yaml.safe_load(f)
    cfg = env_config(os.path.join(HERE, 'configs', 'gehege.yaml'))
    ckpts = watch.checkpoints(RUN)
    policy, untrained = core.NumpyPolicy(os.path.join(RUN, 'policy.npz')), core.NumpyPolicy(ckpts[0][1])
    fig_flow()
    fig_map()
    fig_sim(cfg, policy, untrained)
    rows = fig_curve()
    stats = evaluate_all(cfg, policy, untrained)
    build_pdf(rows, stats, NavEnv(cfg).cfg, traincfg)


if __name__ == '__main__':
    main()
