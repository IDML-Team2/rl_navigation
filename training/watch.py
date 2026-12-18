"""Watch the robot drive in the simulator – and see what training changes.

    python watch.py runs/gehege_ppo_seed0 --follow     # while train.py runs: always the newest policy
    python watch.py runs/gehege_ppo_seed0 --compare    # untrained (left) vs trained (right), same task
    python watch.py runs/gehege_ppo_seed0 --compare --save compare.gif --episodes 6
    python watch.py heading --config configs/gehege.yaml    # hand-written baseline

What you see:
    dark disc + white nose    the Create3 (35 cm), nose = driving direction
    blue rays                 the 24 lidar sectors the policy gets
    wedge in front            safety zone: +-45 degrees, core.SAFE_DIST (0.28 m). Green = free.
                              Red = something is too close -> the robot cannot drive
                              forward, it has to turn away.
    orange discs              objects that are not in the map
    hatched pale discs        LOW objects: below the lidar plane, only the camera sees them
    light cone in front       camera view (core.CAM_FOV); cyan dots = remembered camera points
    small dark bar            the camera housing (can hit things if it sticks out)
    green rings               the goal
    curves on the right       test results during training (100 fixed drives per point)
"""

import argparse
import csv
import glob
import math
import os
import re

# One thread is plenty for drawing; otherwise numpy keeps every CPU core busy while idle.
os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np  # noqa: E402

from rl_nav_sim import core
from rl_nav_sim.env import NavEnv
from rl_nav_sim.grid_map import OCCUPIED, UNKNOWN
from rl_nav_sim.util import env_config, load_policy

FLOOR, WALL, OUTSIDE = '#f3efe6', '#2f3542', '#c9ccd3'
ROBOT, OBJECT, OBJECT_EDGE = '#30343f', '#e58e4b', '#b5622a'
RAY, FREE_ZONE, BLOCKED_ZONE = '#4a90d9', '#35a05a', '#e03b3b'
LOW_OBJECT, CAM_VIEW, CAM_POINT = '#f6d2b3', '#7fd3f0', '#0fb5d6'
RING_COLOR = {'drive': '#4f8cff', 'blocked': '#f43f5e', 'goal': '#34d399', 'collision': '#f43f5e',
              'timeout': '#f0a030'}
OUTCOME_COLOR = {'goal': '#2e9e55', 'collision': '#d93636', 'timeout': '#e09a1f'}
OUTCOME_TEXT = {'goal': 'GOAL REACHED', 'collision': 'COLLISION', 'timeout': 'TIME IS UP'}


def checkpoints(run_dir):
    """[(steps, file)] sorted by steps."""
    files = glob.glob(os.path.join(run_dir, 'checkpoints', 'policy_*.npz'))
    return sorted((int(re.search(r'policy_(\d+)\.npz', f).group(1)), f) for f in files)


def read_progress(run_dir):
    path = os.path.join(run_dir, 'progress.csv')
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]


class Scene:
    """One simulator view (an axes) with its own environment and policy."""

    def __init__(self, ax, env, plt):
        self.ax, self.env, self.plt = ax, env, plt
        self.stats = {'goal': 0, 'collision': 0, 'timeout': 0}
        self.policy, self.label = None, ''
        self.done, self.outcome = True, None
        self.centers = (np.arange(core.N_BINS) + 0.5) / core.N_BINS * 2 * math.pi - math.pi

    def set_policy(self, policy, label):
        if label != self.label:
            self.stats = dict.fromkeys(self.stats, 0)
        self.policy, self.label = policy, label

    def start(self, seed):
        from matplotlib.colors import ListedColormap
        from matplotlib.patches import Circle, Polygon, Wedge
        env, ax = self.env, self.ax
        self.obs, _ = env.reset(seed=seed)
        self.done, self.outcome = False, None
        ax.clear()
        base = env.base_maps[env.map_index]
        cells = np.zeros(base.cells.shape, dtype=int)
        cells[base.cells == UNKNOWN] = 1
        cells[base.cells == OCCUPIED] = 2
        ax.imshow(cells, origin='lower', extent=base.extent(), interpolation='nearest',
                  cmap=ListedColormap([FLOOR, OUTSIDE, WALL]), vmin=0, vmax=2, zorder=0)
        for (ox, oy, orad), low in zip(env.obstacles, env.low):
            ax.add_patch(Circle((ox, oy), orad, fc=LOW_OBJECT if low else OBJECT, ec=OBJECT_EDGE,
                                lw=1.5, hatch='///' if low else None, zorder=3))
        self.camera = bool(env.cfg['camera'])
        if self.camera:
            self.cam_view = Wedge((0, 0), core.CAM_MAX_RANGE, 0, 1, width=core.CAM_MAX_RANGE - core.CAM_MIN_RANGE,
                                  fc=CAM_VIEW, ec='none', alpha=0.13, zorder=1)
            ax.add_patch(self.cam_view)
            self.cam_mem, = ax.plot([], [], '.', color=CAM_POINT, ms=3, alpha=0.8, zorder=4)
        for rad, alpha in ((0.16, 0.15), (0.10, 0.3), (0.04, 0.9)):
            ax.add_patch(Circle(env.goal, rad, fc=OUTCOME_COLOR['goal'], ec='none', alpha=alpha, zorder=2))
        ax.plot(env.x, env.y, 'o', ms=5, mfc='none', mec='#8a8f9c', zorder=2)

        self.zone = Wedge((env.x, env.y), core.SAFE_DIST, 0, 1, fc=FREE_ZONE, ec=FREE_ZONE,
                          alpha=0.22, lw=1, zorder=4)
        ax.add_patch(self.zone)
        self.rays, = ax.plot([], [], '-', color=RAY, lw=0.7, alpha=0.45, zorder=4)
        self.hits, = ax.plot([], [], 'o', color=RAY, ms=2.5, alpha=0.8, zorder=4)
        self.trail, = ax.plot([], [], '-', color=RAY, lw=2.2, alpha=0.9, zorder=5,
                              solid_capstyle='round')
        # Create3 seen from above: body, two wheels, bumper over the front half, light ring
        # (blue = driving, red = closer than SAFE_DIST, green/orange/red at the end), lidar.
        r = env.cfg['robot_radius']
        self.shadow = Circle((env.x, env.y), r, fc='black', ec='none', alpha=0.18, zorder=6)
        self.body = Circle((env.x, env.y), r, fc=ROBOT, ec='#11131a', lw=1.2, zorder=6)
        self.wheels = [Polygon(np.zeros((4, 2)), closed=True, fc='#0b0e13', ec='none', zorder=6)
                       for _ in range(2)]
        self.bumper = Wedge((env.x, env.y), r * 0.98, -97, 97, width=r * 0.16, fc='#c3ccd8',
                            ec='#8d99a8', lw=0.8, zorder=7)
        self.ring = Circle((env.x, env.y), r * 0.6, fc='none', ec=RING_COLOR['drive'], lw=3.2, zorder=7)
        self.puck = Circle((env.x, env.y), r * 0.24, fc='#0b0f15', ec='#5b6170', lw=0.8, zorder=8)
        self.led = Circle((env.x, env.y), r * 0.06, fc=RING_COLOR['drive'], ec='none', zorder=8)
        for patch in (self.shadow, self.body, *self.wheels, self.bumper, self.ring, self.puck, self.led):
            ax.add_patch(patch)
        if self.camera:
            self.cam_body = Polygon(np.zeros((4, 2)), closed=True, fc='#1d2129', ec='#7fd3f0',
                                    lw=1.2, zorder=8)
            ax.add_patch(self.cam_body)
        self.hud = ax.text(0.5, -0.02, '', transform=ax.transAxes, fontsize=9, family='monospace',
                           color='#2f3542', va='top', ha='center', zorder=10)
        self.banner = ax.text(0.5, 0.93, '', transform=ax.transAxes, fontsize=15, weight='bold',
                              ha='center', va='center', color='white', zorder=11)
        x0, x1, y0, y1 = base.extent()
        ax.set_xlim(x0, x1)
        ax.set_ylim(y0, y1)
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        for spine in ax.spines.values():
            spine.set_visible(False)
        self.title()
        self.draw()

    def title(self):
        s = self.stats
        self.ax.set_title(f"{self.label}\ngoal {s['goal']}   timeout {s['timeout']}   "
                          f"collision {s['collision']}", fontsize=10, color='#2f3542')

    def step(self):
        if self.done:
            return
        env = self.env
        self.obs, _, term, trunc, info = env.step(self.policy(self.obs))
        if term or trunc:
            self.done, self.outcome = True, info.get('outcome', 'timeout')
            self.stats[self.outcome] += 1
            self.title()
        self.draw()

    def draw(self):
        env = self.env
        x, y, yaw, r = env.x, env.y, env.yaw, env.cfg['robot_radius']
        c, s = math.cos(yaw), math.sin(yaw)
        self.shadow.center = (x + 0.012, y - 0.012)
        for patch in (self.body, self.ring, self.puck):
            patch.center = (x, y)
        self.bumper.set_center((x, y))
        self.bumper.set_theta1(math.degrees(yaw) - 97)
        self.bumper.set_theta2(math.degrees(yaw) + 97)
        for wheel, side in zip(self.wheels, (-1, 1)):
            corners = [(-0.3 * r, side * 0.78 * r), (0.3 * r, side * 0.78 * r),
                       (0.3 * r, side * 0.94 * r), (-0.3 * r, side * 0.94 * r)]
            wheel.set_xy([(x + u * c - v * s, y + u * s + v * c) for u, v in corners])
        self.led.center = (x + 0.78 * r * c, y + 0.78 * r * s)
        path = np.array(env.path)
        self.trail.set_data(path[:, 0], path[:, 1])
        a = self.centers + yaw
        d = np.minimum(env.bins, core.MAX_RANGE)
        ex, ey = x + d * np.cos(a), y + d * np.sin(a)
        nan = np.full_like(a, np.nan)
        self.rays.set_data(np.column_stack([np.full_like(a, x), ex, nan]).ravel(),
                           np.column_stack([np.full_like(a, y), ey, nan]).ravel())
        seen = d < core.MAX_RANGE
        self.hits.set_data(ex[seen], ey[seen])
        blocked = env.blocked or core.is_blocked(env.bins, tip_dist=core.TIP_SAFE_DIST if self.camera else 0.0)
        if self.camera:
            cx, cy = env._cam_pos()
            (fx0, fy0), (fx1, fy1) = core.CAM_FRONT[0], core.CAM_FRONT[-1]
            self.cam_body.set_xy(env._to_world([(fx0, fy0), (fx1, fy1), (fx1 - 0.03, fy1), (fx0 - 0.03, fy0)]))
            self.cam_view.set_center((cx, cy))
            self.cam_view.set_theta1(math.degrees(yaw - core.CAM_FOV / 2))
            self.cam_view.set_theta2(math.degrees(yaw + core.CAM_FOV / 2))
            mx, my = env.memory.xy[:, 0], env.memory.xy[:, 1]
            self.cam_mem.set_data(mx, my)
        half = core.FRONT_BINS * 360.0 / core.N_BINS
        self.zone.set_center((x, y))
        self.zone.set_theta1(math.degrees(yaw) - half)
        self.zone.set_theta2(math.degrees(yaw) + half)
        light = RING_COLOR[self.outcome or ('blocked' if blocked else 'drive')]
        self.ring.set_edgecolor(light)
        self.led.set_facecolor(light)
        color = BLOCKED_ZONE if blocked else FREE_ZONE
        self.zone.set_facecolor(color)
        self.zone.set_edgecolor(color)
        self.zone.set_alpha(0.45 if blocked else 0.22)
        state = 'something too close in front: must turn away' if blocked else 'way ahead is free'
        self.hud.set_text(f't {env.steps * env.cfg["dt"]:4.1f} s   v {env.v:.2f} m/s   '
                          f'w {env.w:+.2f} rad/s\n{state}')
        self.hud.set_color(BLOCKED_ZONE if blocked else '#2f3542')
        if self.outcome:
            self.trail.set_color(OUTCOME_COLOR[self.outcome])
            self.banner.set_text(OUTCOME_TEXT[self.outcome])
            self.banner.set_bbox(dict(fc=OUTCOME_COLOR[self.outcome], ec='none', pad=6,
                                      boxstyle='round,pad=0.4'))


def draw_curve(ax, rows, marks):
    """Learning curve from progress.csv. marks: [(steps, color)] vertical lines."""
    ax.clear()
    ax.set_facecolor('white')
    if rows:
        steps = [r['steps'] / 1e6 for r in rows]
        for key, name in (('goal', 'goal reached'), ('timeout', 'time is up (stuck)'),
                          ('collision', 'collision')):
            ax.plot(steps, [100 * r[key] for r in rows], '-o', ms=3, lw=2,
                    color=OUTCOME_COLOR[key], label=name)
        ax.annotate(f"{100 * rows[-1]['goal']:.0f} %", (steps[-1], 100 * rows[-1]['goal']),
                    textcoords='offset points', xytext=(6, -3), fontsize=10, weight='bold',
                    color=OUTCOME_COLOR['goal'])
        ax.set_xlim(0, max(steps[-1] * 1.12, 0.3))
    for s, color in marks:
        ax.axvline(s / 1e6, color=color, lw=1.5, ls='--', alpha=0.8)
    ax.set_ylim(-3, 103)
    ax.set_xlabel('training steps (million)', fontsize=9)
    ax.set_ylabel('% of 100 test drives', fontsize=9)
    ax.set_title('What training changes', fontsize=10, color='#2f3542')
    ax.grid(alpha=0.25)
    ax.tick_params(labelsize=8)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    if rows:
        ax.legend(fontsize=8, loc='center right', frameon=False)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('policy', help='run folder, policy.npz, "heading" or "random"')
    p.add_argument('--config', help='env settings; default: the config.yaml of the run folder')
    p.add_argument('--map', help='override the map, e.g. arena:1.8x1.8 or maps/my_map.yaml')
    p.add_argument('--follow', action='store_true', help='load the newest checkpoint before every episode')
    p.add_argument('--compare', action='store_true', help='untrained vs newest policy, same episodes')
    p.add_argument('--speed', type=float, default=3.0, help='x real time')
    p.add_argument('--episodes', type=int, default=0, help='0 = until the window is closed')
    p.add_argument('--seed', type=int, default=5000)
    p.add_argument('--max-steps', type=int, help='shorter episodes (default with --compare: 250)')
    p.add_argument('--save', help='write a .gif instead of opening a window (needs --episodes)')
    args = p.parse_args()

    import matplotlib
    if args.save:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import PillowWriter

    run_dir = args.policy if os.path.isdir(args.policy) else None
    if args.compare and not run_dir:
        raise SystemExit('--compare needs a run folder (runs/<name>_seed<n>)')
    config = args.config or (os.path.join(run_dir, 'config.yaml') if run_dir else None)
    env_cfg = env_config(config, args.map)
    if args.max_steps or args.compare:
        env_cfg['max_steps'] = args.max_steps or 250
    episodes = args.episodes or (6 if args.save else 0)

    n_scenes = 2 if args.compare else 1
    fig = plt.figure(figsize=(13.5, 6.4) if args.compare else (12, 6.2), facecolor='#fbfaf7')
    try:
        fig.canvas.manager.set_window_title('RL navigation – simulator')
    except Exception:
        pass
    if run_dir:
        grid = fig.add_gridspec(1, n_scenes + 1, width_ratios=[1.0] * n_scenes + [0.9],
                                left=0.02, right=0.97, top=0.88, bottom=0.1, wspace=0.12)
        curve_ax = fig.add_subplot(grid[0, n_scenes])
    else:
        grid = fig.add_gridspec(1, 1, left=0.05, right=0.95, top=0.88, bottom=0.05)
        curve_ax = None
    scenes = [Scene(fig.add_subplot(grid[0, i]), NavEnv(env_cfg), plt) for i in range(n_scenes)]

    def refresh_policies():
        """Returns the marks for the curve."""
        if not run_dir:
            if scenes[0].policy is None:
                scenes[0].set_policy(load_policy(args.policy), os.path.basename(args.policy))
            return []
        ckpts = checkpoints(run_dir)
        if not ckpts:
            raise SystemExit(f'{run_dir}: no checkpoints yet – start train.py first')
        newest = scenes[-1]
        if newest.policy is None or args.follow:
            steps, file = ckpts[-1]
            newest.set_policy(core.NumpyPolicy(file), f'after {steps:,} training steps')
            newest.steps = steps
        marks = [(newest.steps, '#2f3542')]
        if args.compare:
            if scenes[0].policy is None:
                steps, file = ckpts[0]
                scenes[0].set_policy(core.NumpyPolicy(file), 'before training' if steps == 0
                                     else f'after {steps:,} training steps')
                scenes[0].steps = steps
            marks.insert(0, (scenes[0].steps, '#9aa0ad'))
        return marks

    def alive():
        return args.save or plt.fignum_exists(fig.number)

    def show(seconds):
        if args.save:
            for _ in range(max(1, int(round(seconds * 15)))) if seconds > 0.2 else range(1):
                writer.grab_frame()
        else:
            plt.pause(seconds)

    def run():
        ep = 0
        while alive() and (episodes == 0 or ep < episodes):
            marks = refresh_policies()
            if curve_ax is not None:
                draw_curve(curve_ax, read_progress(run_dir), marks)
            for scene in scenes:
                scene.start(args.seed + ep)
            frame = 0
            while alive() and not all(s.done for s in scenes):
                for scene in scenes:
                    scene.step()
                frame += 1
                if not args.save or frame % 3 == 0:
                    show(scenes[0].env.cfg['dt'] / args.speed)
            if alive():
                show(1.2)
            ep += 1

    if args.save:
        writer = PillowWriter(fps=15)
        with writer.saving(fig, args.save, dpi=60):
            run()
        print('wrote', args.save)
    else:
        plt.ion()
        plt.show()
        run()


if __name__ == '__main__':
    main()
