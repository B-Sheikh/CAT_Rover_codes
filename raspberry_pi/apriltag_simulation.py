"""
simulation.py - Autonomous rover 2D simulation and Pygame visualization.

Provides:
- Coordinate & mission helpers shared with localize_tags.py
- RoverSimulator: kinematics, A* waypoint following, obstacle replanning,
  excavation/dumping mission state machine, and localization synchronization
- PygameSimWindow: dedicated Pygame 2D arena visualization, animated rover,
  telemetry HUD, and interactive controls
"""
import math
from typing import Any, cast

try:
    import pygame
    PYGAME_AVAILABLE = True
except ImportError:
    pygame = cast(Any, None)
    PYGAME_AVAILABLE = False


FACING = {'east': (1.0, 0.0), 'west': (-1.0, 0.0), 'north': (0.0, 1.0), 'south': (0.0, -1.0)}


def wrap(a):
    """Wrap angle in radians to [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def to_internal(X, Y, W):
    """Rulebook (X right, Y down) -> internal right-handed (x right, y up)."""
    return float(X), float(W) - float(Y)


def to_rulebook(x, y, W):
    """Internal right-handed (x right, y up) -> rulebook (X right, Y down)."""
    return float(x), float(W) - float(y)


def zone_of(X, Y, cfg):
    """Return the arena zone name for rulebook coordinates (X, Y)."""
    L, W = cfg['arena']['length_m'], cfg['arena']['width_m']
    if not (0 <= X <= L and 0 <= Y <= W):
        return 'OUTSIDE ARENA'
    for name in ('start', 'construction', 'excavation'):
        x0, y0, x1, y1 = cfg['zones'][name]
        if x0 <= X <= x1 and y0 <= Y <= y1:
            return name.upper() + ' ZONE'
    return 'OBSTACLE ZONE'


def build_mission_targets(cfg):
    """Build the full autonomous excavation & dumping target sequence across all dig cells and cycles."""
    W = cfg['arena']['width_m']
    off = cfg['bucket_offset_m']
    cycles = max(1, int(cfg.get('cycles', 1)))
    dig_cells = cfg.get('dig_cells', [])
    bx, by = to_internal(*cfg['berm']['center'], W)
    targets = []
    seq = 0
    for cycle in range(cycles):
        for cell_idx, cell in enumerate(dig_cells):
            seq += 1
            dx, dy = to_internal(cell[0], cell[1], W)
            targets.append({
                'name': f'DIG {seq}',
                'kind': 'dig',
                'pos': (dx - off, dy),
                'yaw': 0.0,
                'work': (dx, dy),
                'cycle': cycle + 1,
                'total_cycles': cycles,
                'cell_index': cell_idx + 1,
                'total_cells': len(dig_cells),
            })
            targets.append({
                'name': f'DUMP {seq}',
                'kind': 'dump',
                'pos': (bx + off, by),
                'yaw': math.pi,
                'work': (bx, by),
                'cycle': cycle + 1,
                'total_cycles': cycles,
                'cell_index': cell_idx + 1,
                'total_cells': len(dig_cells),
            })
    return targets


class RoverSimulator:
    """
    2D autonomous rover simulation separated from physical webcam localization.

    - In webcam mode, waits until all configured AprilTags have been detected at
      least once before allowing autonomous execution, and pauses safely if
      camera localization is lost.
    - In test mode, runs the full A* + excavation/dumping mission without a webcam.
    """

    def __init__(self, cfg, planner, test_mode=False, auto_start=False, speed_scale=1.0):
        self.cfg = cfg
        self.planner = planner
        self.test_mode = bool(test_mode)
        self.auto_start = bool(auto_start)
        self.W = float(cfg['arena']['width_m'])
        self.L = float(cfg['arena']['length_m'])

        sim_cfg = cfg.get('simulation', {})
        if 'start_pos' in sim_cfg:
            sx, sy = to_internal(*sim_cfg['start_pos'], self.W)
        else:
            x0, y0, x1, y1 = cfg['zones']['start']
            sx, sy = to_internal((x0 + x1) / 2.0, (y0 + y1) / 2.0, self.W)
        syaw = math.radians(float(sim_cfg.get('start_yaw_deg', 0.0)))
        self.start_pose = (sx, sy, wrap(syaw))

        self.linear_speed = max(0.05, float(sim_cfg.get('linear_speed_mps', 0.8)))
        self.angular_speed = math.radians(max(10.0, float(sim_cfg.get('angular_speed_deg_s', 120.0))))
        self.excavation_duration = max(0.2, float(sim_cfg.get('excavation_duration_s', 2.5)))
        self.dumping_duration = max(0.2, float(sim_cfg.get('dumping_duration_s', 2.5)))
        self.waypoint_tol = max(0.02, float(sim_cfg.get('waypoint_tol_m', 0.08)))
        self.speed_scale = max(0.25, min(4.0, float(speed_scale)))

        self.configured_tag_ids = [t['id'] for t in cfg['tags']]
        self.configured_tag_set = set(self.configured_tag_ids)
        self.targets = build_mission_targets(cfg)

        self.detected_tags_ever = set(self.configured_tag_ids) if self.test_mode else set()
        self.active_tags = set(self.configured_tag_ids) if self.test_mode else set()
        self.loc_locked = bool(self.test_mode)
        self.cam_pose = None
        self.last_fix = None
        self.sim_loc_loss = False  # Test-mode toggle to verify localization-loss pause/resume

        self.alert_msg = ''
        self.alert_timer = 0.0
        self.reset(keep_tags=True)

        if self.test_mode and self.auto_start:
            self.start()

    @property
    def all_tags_detected(self):
        return len(self.detected_tags_ever) >= len(self.configured_tag_ids)

    def current_target(self):
        return self.targets[self.target_idx] if self.target_idx < len(self.targets) else None

    def set_alert(self, msg, duration=3.5):
        self.alert_msg = msg
        self.alert_timer = duration

    def set_speed_scale(self, scale):
        self.speed_scale = round(max(0.25, min(4.0, float(scale))), 2)

    def adjust_speed(self, delta):
        self.set_speed_scale(self.speed_scale + delta)

    def reset(self, keep_tags=True):
        """Reset rover to start position and mission to first target."""
        self.x, self.y, self.yaw = self.start_pose
        self.trail = [(self.x, self.y)]
        self.distance_travelled = 0.0
        self.target_idx = 0
        self.phase = 'NAVIGATING'
        self.work_elapsed = 0.0
        self.path = []
        self.wp_idx = 0
        self.plan_version = -1

        if not keep_tags and not self.test_mode:
            self.detected_tags_ever.clear()

        if self.test_mode or self.all_tags_detected:
            self.state = 'READY'
            self.movement_status = 'READY'
        else:
            self.state = 'WAITING_TAGS'
            self.movement_status = 'WAITING FOR TAGS'

        self._plan_to_current(announce=False)
        print(f'[SIM] Reset to start ({self.start_pose[0]:.2f}, {self.start_pose[1]:.2f}). State: {self.state}')

    def start(self):
        """Start or resume the autonomous simulation if all configured tags have been detected."""
        if not self.test_mode and not self.all_tags_detected:
            msg = f'Scan all AprilTags first ({len(self.detected_tags_ever)}/{len(self.configured_tag_ids)})'
            self.set_alert(msg)
            print(f'[SIM] Cannot start: {msg}')
            return False

        if self.state in ('STOPPED', 'MISSION_COMPLETE'):
            self.reset(keep_tags=True)

        if self.state == 'PAUSED_USER':
            self.toggle_pause()
            return True

        if not self.effective_locked():
            self.state = 'PAUSED_LOST_LOC'
            self.movement_status = 'PAUSED (LOC LOST)'
            self.set_alert('Waiting for active tag localization fix...')
            print('[SIM] Armed: waiting for active localization fix to move.')
            return True

        self.state = 'RUNNING'
        self._plan_to_current(announce=True)
        print(f'[SIM] Mission started! Targets: {len(self.targets)} ({self.cfg.get("cycles", 1)} cycles)')
        return True

    def toggle_pause(self):
        """Pause or resume user-controlled simulation."""
        if self.state in ('RUNNING', 'PAUSED_LOST_LOC'):
            self.state = 'PAUSED_USER'
            self.movement_status = 'PAUSED'
            print('[SIM] Simulation paused by user.')
        elif self.state == 'PAUSED_USER':
            if not self.effective_locked():
                self.state = 'PAUSED_LOST_LOC'
                self.movement_status = 'PAUSED (LOC LOST)'
                print('[SIM] Resumed, waiting for localization fix.')
            else:
                self.state = 'RUNNING'
                print('[SIM] Simulation resumed.')

    def stop(self):
        """Stop autonomous simulation immediately."""
        if self.state != 'STOPPED':
            self.state = 'STOPPED'
            self.movement_status = 'STOPPED'
            print('[SIM] Simulation stopped.')

    def effective_locked(self):
        """Whether localization is currently valid for simulated movement."""
        if self.test_mode:
            return not self.sim_loc_loss
        return self.loc_locked

    def toggle_test_loc_loss(self):
        """Toggle simulated localization loss in test mode."""
        if not self.test_mode:
            return
        self.sim_loc_loss = not self.sim_loc_loss
        self.update_localization(self.active_tags, not self.sim_loc_loss)

    def update_localization(self, detected_ids, locked, cam_pose=None, fix=None):
        """Synchronize tag detection state and localization lock from webcam/test source."""
        if not self.test_mode:
            valid = {int(i) for i in (detected_ids or ()) if int(i) in self.configured_tag_set}
            newly_seen = sorted(valid - self.detected_tags_ever)
            if newly_seen:
                self.detected_tags_ever.update(newly_seen)
                print(f'[TAGS] Detected tag(s) {newly_seen} -> cumulative '
                      f'{len(self.detected_tags_ever)}/{len(self.configured_tag_ids)}: '
                      f'{sorted(self.detected_tags_ever)}')
                if self.all_tags_detected:
                    print(f'[TAGS] All {len(self.configured_tag_ids)} configured tags detected! Simulation ready.')
                    self.set_alert('All AprilTags detected! Ready to start.', 4.0)
            self.active_tags = valid
            self.loc_locked = bool(locked)
            self.cam_pose = cam_pose
            self.last_fix = fix
        else:
            self.loc_locked = not self.sim_loc_loss

        if self.state == 'WAITING_TAGS' and self.all_tags_detected:
            self.state = 'READY'
            self.movement_status = 'READY'
            if self.auto_start:
                self.start()

        eff_locked = self.effective_locked()
        if self.state == 'RUNNING' and not eff_locked:
            self.state = 'PAUSED_LOST_LOC'
            self.movement_status = 'PAUSED (LOC LOST)'
            self.set_alert('Localization lost - simulation paused', 3.0)
            print('[SIM] Localization lost - simulation paused safely.')
        elif self.state == 'PAUSED_LOST_LOC' and eff_locked:
            self.state = 'RUNNING'
            self.set_alert('Localization restored - resuming', 2.5)
            print('[SIM] Localization fix returned - resuming simulation.')

    def _plan_to_current(self, announce=True):
        t = self.current_target()
        self.plan_version = self.planner.version
        if t is None:
            self.path = []
            self.wp_idx = 0
            return
        new_path = self.planner.plan((self.x, self.y), t['pos'])
        if not new_path:
            self.path = []
            self.wp_idx = 0
            if announce:
                print(f'[PLAN] No collision-free path to {t["name"]} - blocked by obstacles!')
            return
        self.path = new_path
        dist0 = math.hypot(new_path[0][0] - self.x, new_path[0][1] - self.y)
        self.wp_idx = 1 if (len(new_path) > 1 and dist0 <= self.waypoint_tol) else 0
        if announce:
            print(f'[PLAN] Planned A* path to {t["name"]}: {len(new_path)} waypoints')

    def _replan_if_needed(self):
        t = self.current_target()
        if t is None or self.phase != 'NAVIGATING':
            return
        version_changed = self.plan_version != self.planner.version
        remaining = self.path[self.wp_idx:] if self.path else []
        blocked = bool(remaining) and not self.planner.is_path_clear(remaining, from_pos=(self.x, self.y))
        if version_changed or blocked or not self.path:
            was_empty = not self.path
            self._plan_to_current(announce=True)
            if not was_empty and self.path and (version_changed or blocked):
                self.set_alert(f'Route replanned around obstacles ({t["name"]})', 2.0)

    def stage_label(self):
        """Human-readable mission stage string for HUD and logs."""
        if self.state == 'WAITING_TAGS':
            return f'WAITING FOR TAGS ({len(self.detected_tags_ever)}/{len(self.configured_tag_ids)})'
        if self.state == 'READY':
            return 'READY TO START'
        if self.state == 'PAUSED_LOST_LOC':
            return 'PAUSED - LOCALIZATION LOST'
        if self.state == 'PAUSED_USER':
            return 'PAUSED (USER)'
        if self.state == 'STOPPED':
            return 'STOPPED'
        if self.state == 'MISSION_COMPLETE':
            return 'MISSION COMPLETE'

        t = self.current_target()
        if t is None:
            return 'MISSION COMPLETE'
        if self.phase == 'NAVIGATING':
            if not self.path:
                return 'PATH BLOCKED - CLEAR OBSTACLE'
            return 'NAVIGATING TO DIG' if t['kind'] == 'dig' else 'NAVIGATING TO BERM'
        if self.phase == 'ALIGNING':
            return f'ALIGNING FOR {t["kind"].upper()}'
        if self.phase == 'EXCAVATING':
            rem = max(0.0, self.excavation_duration - self.work_elapsed)
            return f'EXCAVATING ({rem:.1f}s)'
        if self.phase == 'DUMPING':
            rem = max(0.0, self.dumping_duration - self.work_elapsed)
            return f'DUMPING ({rem:.1f}s)'
        return self.phase

    def _step_sub(self, dt):
        t = self.current_target()
        if t is None:
            self.state = 'MISSION_COMPLETE'
            self.phase = 'COMPLETE'
            self.movement_status = 'STOPPED'
            self.path = []
            return

        if self.phase == 'NAVIGATING':
            if not self.path or self.wp_idx >= len(self.path):
                self.movement_status = 'BLOCKED (NO PATH)'
                return

            wx, wy = self.path[self.wp_idx]
            dx, dy = wx - self.x, wy - self.y
            dist = math.hypot(dx, dy)

            if dist <= self.waypoint_tol:
                self.wp_idx += 1
                if self.wp_idx >= len(self.path):
                    self.phase = 'ALIGNING'
                    self.movement_status = 'ALIGNING'
                return

            desired_yaw = math.atan2(dy, dx)
            yaw_err = wrap(desired_yaw - self.yaw)
            max_turn = self.angular_speed * self.speed_scale * dt

            if abs(yaw_err) <= max_turn:
                self.yaw = desired_yaw
            else:
                self.yaw = wrap(self.yaw + math.copysign(max_turn, yaw_err))

            if abs(yaw_err) > math.radians(18.0):
                self.movement_status = 'ROTATING'
                return

            step_dist = min(dist, self.linear_speed * self.speed_scale * dt)
            nx = self.x + step_dist * math.cos(self.yaw)
            ny = self.y + step_dist * math.sin(self.yaw)
            self.distance_travelled += math.hypot(nx - self.x, ny - self.y)
            self.x, self.y = nx, ny
            self.movement_status = 'MOVING'

            if not self.trail or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) >= 0.04:
                self.trail.append((self.x, self.y))
                if len(self.trail) > 2000:
                    del self.trail[:500]

            if math.hypot(wx - self.x, wy - self.y) <= self.waypoint_tol:
                self.wp_idx += 1
                if self.wp_idx >= len(self.path):
                    self.phase = 'ALIGNING'
                    self.movement_status = 'ALIGNING'

        elif self.phase == 'ALIGNING':
            yaw_err = wrap(t['yaw'] - self.yaw)
            max_turn = self.angular_speed * self.speed_scale * dt
            if abs(yaw_err) <= max(max_turn, math.radians(2.0)):
                self.yaw = t['yaw']
                self.work_elapsed = 0.0
                self.phase = 'EXCAVATING' if t['kind'] == 'dig' else 'DUMPING'
                self.movement_status = f'STOPPED ({self.phase})'
                print(f'[SIM] Arrived at {t["name"]}; starting {self.phase.lower()}...')
            else:
                self.yaw = wrap(self.yaw + math.copysign(max_turn, yaw_err))
                self.movement_status = 'ALIGNING'

        elif self.phase in ('EXCAVATING', 'DUMPING'):
            self.movement_status = f'STOPPED ({self.phase})'
            dur = self.excavation_duration if self.phase == 'EXCAVATING' else self.dumping_duration
            self.work_elapsed += dt * self.speed_scale
            if self.work_elapsed >= dur:
                print(f'[SIM] Completed {t["name"]}.')
                self.target_idx += 1
                if self.target_idx >= len(self.targets):
                    self.state = 'MISSION_COMPLETE'
                    self.phase = 'COMPLETE'
                    self.movement_status = 'STOPPED'
                    self.path = []
                    self.set_alert('MISSION COMPLETE!', 6.0)
                    print(f'[SIM] MISSION COMPLETE! Distance travelled: {self.distance_travelled:.2f} m')
                else:
                    self.phase = 'NAVIGATING'
                    self._plan_to_current(announce=True)

    def step(self, dt):
        """Advance the simulation by dt seconds."""
        if self.alert_timer > 0.0:
            self.alert_timer = max(0.0, self.alert_timer - dt)
            if self.alert_timer == 0.0:
                self.alert_msg = ''

        # Always keep the preview / active route synchronized with obstacle edits
        self._replan_if_needed()

        if self.state != 'RUNNING':
            return

        if not self.effective_locked():
            self.state = 'PAUSED_LOST_LOC'
            self.movement_status = 'PAUSED (LOC LOST)'
            return

        dt = min(max(dt, 0.0), 0.25)
        sub_max = 0.02
        while dt > 1e-6 and self.state == 'RUNNING':
            h = min(dt, sub_max)
            self._step_sub(h)
            dt -= h


# ----------------------------------------------------------------------------- Pygame UI
class PygameSimWindow:
    """Dedicated Pygame simulation window with arena visualization, rover animation, and controls."""

    PANEL_W = 390
    TOP_BAR_H = 48
    BOT_BAR_H = 32
    MARGIN = 42

    def __init__(self, cfg, planner, sim):
        if not PYGAME_AVAILABLE:
            raise RuntimeError('pygame is not installed. Run: pip install -r requirements.txt')

        self.cfg = cfg
        self.planner = planner
        self.sim = sim
        self.L = float(cfg['arena']['length_m'])
        self.W = float(cfg['arena']['width_m'])

        pygame.init()
        pygame.display.set_caption('Autonomous Rover Localization & 2D Simulation')

        self.scale = min(820.0 / self.L, 580.0 / self.W)
        self.arena_px_w = int(round(self.L * self.scale))
        self.arena_px_h = int(round(self.W * self.scale))
        self.map_w = self.arena_px_w + 2 * self.MARGIN
        self.map_h = max(self.arena_px_h + 2 * self.MARGIN, 620)
        self.win_w = self.map_w + self.PANEL_W
        self.win_h = self.TOP_BAR_H + self.map_h + self.BOT_BAR_H

        self.screen = pygame.display.set_mode((self.win_w, self.win_h))
        self.font_title = pygame.font.SysFont('Segoe UI', 20, bold=True)
        self.font_hdr = pygame.font.SysFont('Segoe UI', 16, bold=True)
        self.font_body = pygame.font.SysFont('Consolas', 14)
        self.font_small = pygame.font.SysFont('Segoe UI', 13)
        self.font_tiny = pygame.font.SysFont('Consolas', 12)
        self.font_banner = pygame.font.SysFont('Segoe UI', 28, bold=True)

        self.obstacle_tool = 'rock'  # 'rock', 'crater', 'remove'
        self.buttons = []
        self.quit_requested = False

    def px(self, x, y):
        """Internal meters (x right, y up) -> Pygame screen pixels."""
        sx = int(round(self.MARGIN + x * self.scale))
        sy = int(round(self.TOP_BAR_H + self.MARGIN + (self.W - y) * self.scale))
        return sx, sy

    def inv(self, px_x, px_y):
        """Pygame screen pixels -> internal meters (x, y)."""
        x = (px_x - self.MARGIN) / self.scale
        y = self.W - (px_y - self.TOP_BAR_H - self.MARGIN) / self.scale
        return x, y

    def _rect_rb(self, rect):
        x0, y0, x1, y1 = rect
        p0 = self.px(x0, self.W - y0)
        p1 = self.px(x1, self.W - y1)
        left = min(p0[0], p1[0])
        top = min(p0[1], p1[1])
        w = max(1, abs(p1[0] - p0[0]))
        h = max(1, abs(p1[1] - p0[1]))
        return pygame.Rect(left, top, w, h)

    def handle_events(self):
        """Process Pygame keyboard and mouse events. Returns False if quit requested."""
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                self.quit_requested = True
                return False
            if ev.type == pygame.KEYDOWN:
                k = ev.key
                if k in (pygame.K_q, pygame.K_ESCAPE):
                    self.quit_requested = True
                    return False
                elif k == pygame.K_s:
                    self.sim.start()
                elif k in (pygame.K_p, pygame.K_SPACE):
                    if self.sim.state == 'READY':
                        self.sim.start()
                    else:
                        self.sim.toggle_pause()
                elif k == pygame.K_r:
                    self.sim.reset(keep_tags=True)
                elif k == pygame.K_x:
                    self.sim.stop()
                elif k == pygame.K_c:
                    self.planner.clear()
                    print('[SIM] Cleared all virtual obstacles.')
                elif k in (pygame.K_EQUALS, pygame.K_PLUS, pygame.K_RIGHTBRACKET):
                    self.sim.adjust_speed(0.25)
                elif k in (pygame.K_MINUS, pygame.K_LEFTBRACKET):
                    self.sim.adjust_speed(-0.25)
                elif k == pygame.K_1:
                    self.obstacle_tool = 'rock'
                elif k == pygame.K_2:
                    self.obstacle_tool = 'crater'
                elif k == pygame.K_3:
                    self.obstacle_tool = 'remove'
                elif k == pygame.K_l and self.sim.test_mode:
                    self.sim.toggle_test_loc_loss()

            elif ev.type == pygame.MOUSEBUTTONDOWN:
                mx, my = ev.pos
                # Check sidebar buttons first
                if ev.button == 1:
                    for rect, action in self.buttons:
                        if rect.collidepoint(mx, my):
                            action()
                            return True
                # Check arena map click
                ax, ay = self.inv(mx, my)
                if 0.0 <= ax <= self.L and 0.0 <= ay <= self.W:
                    if ev.button == 3 or (ev.button == 1 and self.obstacle_tool == 'remove'):
                        removed = self.planner.remove_nearest(ax, ay)
                        if removed:
                            print(f'[SIM] Removed {removed[0]} at ({removed[1]:.2f}, {removed[2]:.2f})')
                    elif ev.button == 1:
                        kind = 'crater' if self.obstacle_tool == 'crater' else 'rock'
                        self.planner.add(kind, ax, ay)
                        print(f'[SIM] Added {kind} at ({ax:.2f}, {ay:.2f})')
        return True

    def _draw_button(self, rect, label, action, bg=(58, 66, 82), fg=(240, 244, 248),
                     border=(95, 108, 130), active=False, disabled=False):
        mx, my = pygame.mouse.get_pos()
        hovered = rect.collidepoint(mx, my) and not disabled
        if disabled:
            fill = (42, 46, 54)
            text_col = (120, 126, 138)
        elif active:
            fill = (45, 135, 95)
            text_col = (255, 255, 255)
        elif hovered:
            fill = tuple(min(255, c + 22) for c in bg)
            text_col = fg
        else:
            fill = bg
            text_col = fg
        pygame.draw.rect(self.screen, fill, rect, border_radius=6)
        pygame.draw.rect(self.screen, border, rect, width=1, border_radius=6)
        surf = self.font_small.render(label, True, text_col)
        self.screen.blit(surf, surf.get_rect(center=rect.center))
        if not disabled:
            self.buttons.append((rect, action))

    def _draw_arena(self, now):
        # Background
        arena_rect = self._rect_rb([0, 0, self.L, self.W])
        pygame.draw.rect(self.screen, (244, 246, 249), arena_rect)

        # Zones
        zone_colors = {
            'start': ((200, 236, 206), 'START'),
            'construction': ((232, 214, 194), 'CONSTRUCTION'),
            'excavation': ((226, 206, 238), 'EXCAVATION'),
        }
        for name, (col, label) in zone_colors.items():
            r = self._rect_rb(self.cfg['zones'][name])
            pygame.draw.rect(self.screen, col, r)
            lbl = self.font_tiny.render(label, True, (90, 96, 106))
            self.screen.blit(lbl, (r.left + 6, r.top + 4))

        # Grid & metre labels
        step = 1.0 if self.L > 6.0 else 0.5
        v = 0.0
        while v <= self.L + 1e-6:
            p_top = self.px(v, self.W)
            p_bot = self.px(v, 0.0)
            pygame.draw.line(self.screen, (218, 222, 228), p_top, p_bot, 1)
            lbl = self.font_tiny.render(f'{v:g}m', True, (150, 158, 170))
            self.screen.blit(lbl, (p_top[0] - 8, p_top[1] - 18))
            v += step
        v = 0.0
        while v <= self.W + 1e-6:
            p_left = self.px(0.0, self.W - v)
            p_right = self.px(self.L, self.W - v)
            pygame.draw.line(self.screen, (218, 222, 228), p_left, p_right, 1)
            lbl = self.font_tiny.render(f'{v:g}', True, (150, 158, 170))
            self.screen.blit(lbl, (p_left[0] - 24, p_left[1] - 7))
            v += step

        # Virtual safety fence outline (robot circumscribed radius inside wall)
        rad = self.planner.radius
        if 2 * rad < self.L and 2 * rad < self.W:
            f0 = self.px(rad, self.W - rad)
            f1 = self.px(self.L - rad, rad)
            fence_rect = pygame.Rect(f0[0], f0[1], f1[0] - f0[0], f1[1] - f0[1])
            pygame.draw.rect(self.screen, (195, 202, 212), fence_rect, width=1)

        # Outer arena border
        pygame.draw.rect(self.screen, (45, 52, 64), arena_rect, width=2)

        # Berm
        bx, by = to_internal(*self.cfg['berm']['center'], self.W)
        bw = int(round(self.cfg['berm']['length_m'] * self.scale))
        bh = int(round(self.cfg['berm']['width_m'] * self.scale))
        bc = self.px(bx, by)
        berm_rect = pygame.Rect(bc[0] - bw // 2, bc[1] - bh // 2, bw, bh)
        pygame.draw.ellipse(self.screen, (170, 215, 170), berm_rect)
        pygame.draw.ellipse(self.screen, (40, 130, 55), berm_rect, width=2)
        blbl = self.font_tiny.render('BERM', True, (30, 100, 40))
        self.screen.blit(blbl, blbl.get_rect(center=bc))

        # Dig cells
        for idx, (dx, dy) in enumerate(self.cfg['dig_cells'], start=1):
            dc = self.px(*to_internal(dx, dy, self.W))
            pygame.draw.circle(self.screen, (145, 55, 175), dc, 7, width=2)
            dlbl = self.font_tiny.render(f'D{idx}', True, (120, 40, 150))
            self.screen.blit(dlbl, (dc[0] + 9, dc[1] - 7))

        # AprilTags (undetected = red, cumulative detected = green, active = lime highlight)
        for t in self.cfg['tags']:
            tx, ty = to_internal(t['X'], t['Y'], self.W)
            nx, ny = FACING[t['facing']]
            a = self.px(tx - 0.14 * ny, ty + 0.14 * nx)
            b = self.px(tx + 0.14 * ny, ty - 0.14 * nx)
            center = self.px(tx, ty)
            tip = self.px(tx + 0.28 * nx, ty + 0.28 * ny)

            ever_seen = t['id'] in self.sim.detected_tags_ever
            live_seen = t['id'] in self.sim.active_tags and self.sim.effective_locked()
            if live_seen:
                tag_col = (25, 200, 75)
                pygame.draw.circle(self.screen, (150, 245, 160), center, 10, width=2)
            elif ever_seen:
                tag_col = (34, 155, 70)
            else:
                tag_col = (210, 50, 50)

            pygame.draw.line(self.screen, tag_col, a, b, 6)
            pygame.draw.line(self.screen, tag_col, center, tip, 2)
            id_surf = self.font_tiny.render(f'T{t["id"]}', True, tag_col)
            self.screen.blit(id_surf, (tip[0] + 3, tip[1] - 7))

        # Obstacles (+ inflated robot clearance outline)
        for kind, ox, oy, orad in self.planner.obstacles:
            oc = self.px(ox, oy)
            px_r = max(4, int(round(orad * self.scale)))
            px_inf = max(px_r + 2, int(round((orad + self.planner.radius) * self.scale)))
            fill_col = (210, 115, 35) if kind == 'rock' else (50, 120, 225)
            pygame.draw.circle(self.screen, fill_col, oc, px_r)
            pygame.draw.circle(self.screen, (35, 40, 48), oc, px_r, width=1)
            pygame.draw.circle(self.screen, fill_col, oc, px_inf, width=1)

        # Target markers and active target highlight
        cur_t = self.sim.current_target()
        for tgt in self.sim.targets:
            tp = self.px(*tgt['pos'])
            pygame.draw.line(self.screen, (175, 140, 195), (tp[0] - 4, tp[1] - 4), (tp[0] + 4, tp[1] + 4), 1)
            pygame.draw.line(self.screen, (175, 140, 195), (tp[0] - 4, tp[1] + 4), (tp[0] + 4, tp[1] - 4), 1)

        if cur_t:
            tp = self.px(*cur_t['pos'])
            wp = self.px(*cur_t['work'])
            pygame.draw.line(self.screen, (165, 45, 185), tp, wp, 2)
            pygame.draw.circle(self.screen, (165, 45, 185), tp, 10, width=2)
            tlbl = self.font_tiny.render(cur_t['name'], True, (145, 30, 165))
            self.screen.blit(tlbl, (tp[0] + 12, tp[1] - 8))

        # Planned A* route
        if self.sim.path:
            rem_pts = [(self.sim.x, self.sim.y)] + self.sim.path[self.sim.wp_idx:]
            if len(rem_pts) >= 2:
                px_pts = [self.px(*p) for p in rem_pts]
                pygame.draw.lines(self.screen, (0, 145, 220), False, px_pts, 3)
                for p in px_pts[1:]:
                    pygame.draw.circle(self.screen, (0, 110, 185), p, 4)

        # Rover driven trail
        if len(self.sim.trail) >= 2:
            tr_pts = [self.px(*p) for p in self.sim.trail]
            pygame.draw.lines(self.screen, (125, 138, 150), False, tr_pts, 2)

        # Webcam localized camera pose (kept strictly separate from simulated rover)
        if not self.sim.test_mode and self.sim.cam_pose is not None:
            cx, cy, cyaw = self.sim.cam_pose
            cp = self.px(cx, cy)
            cam_col = (15, 175, 165) if self.sim.loc_locked else (150, 155, 165)
            # Sightlines to currently seen tags
            if self.sim.loc_locked:
                for t in self.cfg['tags']:
                    if t['id'] in self.sim.active_tags:
                        tp = self.px(*to_internal(t['X'], t['Y'], self.W))
                        pygame.draw.line(self.screen, (85, 200, 120), cp, tp, 1)
            # Camera heading vector + marker
            cam_hdg = cyaw + math.radians(self.cfg['camera_mount']['yaw_deg'])
            tip = self.px(cx + 0.55 * math.cos(cam_hdg), cy + 0.55 * math.sin(cam_hdg))
            pygame.draw.circle(self.screen, cam_col, cp, 7, width=2)
            pygame.draw.line(self.screen, cam_col, cp, tip, 2)
            clbl = self.font_tiny.render('CAM' if self.sim.loc_locked else 'CAM (LAST)', True, cam_col)
            self.screen.blit(clbl, (cp[0] + 9, cp[1] + 6))

        # Simulated Rover
        self._draw_rover(now)

        # Arena overlay banners (Mission complete / Localization lost / Blocked / Alert)
        if self.sim.state == 'MISSION_COMPLETE':
            self._draw_banner('MISSION COMPLETE', (24, 150, 75))
        elif self.sim.state == 'PAUSED_LOST_LOC':
            self._draw_banner('LOCALIZATION LOST - PAUSED', (210, 60, 50))
        elif self.sim.state == 'RUNNING' and self.sim.phase == 'NAVIGATING' and not self.sim.path:
            self._draw_banner('PATH BLOCKED - REMOVE OBSTACLE', (205, 125, 25))
        elif self.sim.alert_msg:
            self._draw_banner(self.sim.alert_msg, (50, 110, 195), y_offset=34)

    def _draw_rover(self, now):
        rx, ry, ryaw = self.sim.x, self.sim.y, self.sim.yaw
        r_cfg = self.cfg['robot']
        hl = r_cfg['length_m'] / 2.0
        hw = r_cfg['width_m'] / 2.0
        c, s = math.cos(ryaw), math.sin(ryaw)

        def to_world_px(lx, ly):
            return self.px(rx + c * lx - s * ly, ry + s * lx + c * ly)

        body_pts = [to_world_px(hl, hw), to_world_px(hl, -hw), to_world_px(-hl, -hw), to_world_px(-hl, hw)]
        if self.sim.state == 'PAUSED_LOST_LOC':
            body_col = (210, 95, 70)
        elif self.sim.state == 'MISSION_COMPLETE':
            body_col = (40, 175, 95)
        elif self.sim.state == 'RUNNING':
            body_col = (35, 115, 225)
        else:
            body_col = (95, 110, 130)

        pygame.draw.polygon(self.screen, body_col, body_pts)
        pygame.draw.polygon(self.screen, (20, 26, 36), body_pts, width=2)

        # Bucket / front indicator
        bucket_pts = [to_world_px(hl + 0.08, hw * 0.75), to_world_px(hl + 0.08, -hw * 0.75),
                      to_world_px(hl, -hw * 0.75), to_world_px(hl, hw * 0.75)]
        pygame.draw.polygon(self.screen, (240, 185, 45), bucket_pts)

        # Heading arrow
        center_px = self.px(rx, ry)
        arrow_px = to_world_px(hl * 1.45, 0.0)
        pygame.draw.line(self.screen, (255, 255, 255), center_px, arrow_px, 3)
        pygame.draw.circle(self.screen, (255, 255, 255), center_px, 3)

        # Animated excavation / dumping indicator
        if self.sim.state == 'RUNNING' and self.sim.phase in ('EXCAVATING', 'DUMPING'):
            pulse = 10 + int(6 * (0.5 + 0.5 * math.sin(now * 10.0)))
            ring_col = (240, 145, 25) if self.sim.phase == 'EXCAVATING' else (40, 185, 85)
            front_px = to_world_px(hl + 0.14, 0.0)
            pygame.draw.circle(self.screen, ring_col, front_px, pulse, width=3)

        # Rover label
        X, Y = to_rulebook(rx, ry, self.W)
        hdg = math.degrees(ryaw) % 360.0
        tag = self.font_tiny.render(f'ROVER ({X:.2f},{Y:.2f}) {hdg:.0f}°', True, (25, 30, 40))
        self.screen.blit(tag, (center_px[0] + 10, center_px[1] - 24))

    def _draw_banner(self, text, bg_col, y_offset=None):
        surf = self.font_banner.render(text, True, (255, 255, 255))
        pad_x, pad_y = 24, 10
        w, h = surf.get_width() + 2 * pad_x, surf.get_height() + 2 * pad_y
        cx = self.map_w // 2
        cy = (self.TOP_BAR_H + self.MARGIN + y_offset) if y_offset else (self.TOP_BAR_H + self.map_h // 2)
        rect = pygame.Rect(cx - w // 2, cy - h // 2, w, h)
        pygame.draw.rect(self.screen, bg_col, rect, border_radius=8)
        pygame.draw.rect(self.screen, (255, 255, 255), rect, width=2, border_radius=8)
        self.screen.blit(surf, surf.get_rect(center=rect.center))

    def _draw_top_bar(self):
        pygame.draw.rect(self.screen, (24, 28, 36), (0, 0, self.win_w, self.TOP_BAR_H))
        pygame.draw.line(self.screen, (52, 60, 74), (0, self.TOP_BAR_H - 1), (self.win_w, self.TOP_BAR_H - 1), 1)
        title = self.font_title.render('Autonomous Rover Localization & 2D Simulation', True, (238, 242, 248))
        self.screen.blit(title, (16, 11))

        # Status pills on top right
        x_cursor = self.win_w - 16
        if self.sim.test_mode:
            mode_txt = 'TEST MODE (LOC LOST)' if self.sim.sim_loc_loss else 'TEST MODE (NO WEBCAM)'
            mode_col = (195, 65, 55) if self.sim.sim_loc_loss else (35, 130, 175)
        else:
            mode_txt = 'CAM: LOCKED' if self.sim.loc_locked else 'CAM: NO FIX / LOST'
            mode_col = (35, 155, 85) if self.sim.loc_locked else (195, 60, 55)

        for txt, col in ((mode_txt, mode_col),
                         (f'TAGS: {len(self.sim.detected_tags_ever)}/{len(self.sim.configured_tag_ids)}',
                          (35, 155, 85) if self.sim.all_tags_detected else (200, 135, 35))):
            s = self.font_small.render(txt, True, (255, 255, 255))
            pw = s.get_width() + 20
            rect = pygame.Rect(x_cursor - pw, 10, pw, 28)
            pygame.draw.rect(self.screen, col, rect, border_radius=6)
            self.screen.blit(s, s.get_rect(center=rect.center))
            x_cursor -= (pw + 10)

    def _draw_sidebar(self):
        sx = self.map_w
        sy = self.TOP_BAR_H
        sh = self.map_h
        pygame.draw.rect(self.screen, (30, 35, 44), (sx, sy, self.PANEL_W, sh))
        pygame.draw.line(self.screen, (55, 64, 78), (sx, sy), (sx, sy + sh), 1)

        self.buttons.clear()
        x = sx + 16
        y = sy + 14
        w = self.PANEL_W - 32

        def header(text):
            nonlocal y
            s = self.font_hdr.render(text, True, (145, 185, 240))
            self.screen.blit(s, (x, y))
            y += 23

        def kv(label, val, val_col=(232, 236, 242)):
            nonlocal y
            ls = self.font_small.render(label, True, (158, 168, 184))
            vs = self.font_body.render(val, True, val_col)
            self.screen.blit(ls, (x, y))
            self.screen.blit(vs, (x + 148, y))
            y += 21

        header('MISSION & LOCALIZATION')
        stage = self.sim.stage_label()
        stage_col = (80, 220, 130) if self.sim.state == 'MISSION_COMPLETE' else (
            (250, 110, 95) if 'LOST' in stage or 'BLOCKED' in stage else (
                (250, 195, 80) if self.sim.state in ('WAITING_TAGS', 'PAUSED_USER') else (110, 200, 255)
            )
        )
        stage_surf = self.font_hdr.render(stage, True, stage_col)
        self.screen.blit(stage_surf, (x, y))
        y += 26

        cur_t = self.sim.current_target()
        tgt_txt = f"{cur_t['name']} (C{cur_t['cycle']}/{cur_t['total_cycles']})" if cur_t else 'ALL TARGETS DONE'
        kv('Current Target:', tgt_txt)

        done_n = min(self.sim.target_idx, len(self.sim.targets))
        tot_n = len(self.sim.targets)
        pct = int(round(100.0 * done_n / tot_n)) if tot_n else 100
        comp_txt = 'MISSION COMPLETE' if self.sim.state == 'MISSION_COMPLETE' else f'{done_n}/{tot_n} steps ({pct}%)'
        kv('Completion:', comp_txt, (90, 225, 135) if self.sim.state == 'MISSION_COMPLETE' else (232, 236, 242))

        # Progress bar
        bar_rect = pygame.Rect(x, y, w, 8)
        pygame.draw.rect(self.screen, (52, 58, 70), bar_rect, border_radius=4)
        if tot_n > 0 and done_n > 0:
            fill_w = max(4, int(w * (done_n / tot_n)))
            pygame.draw.rect(self.screen, (55, 185, 110), pygame.Rect(x, y, fill_w, 8), border_radius=4)
        y += 16

        # Tag checklist badges
        kv('Tags Detected:', f'{len(self.sim.detected_tags_ever)} / {len(self.sim.configured_tag_ids)}',
           (90, 225, 135) if self.sim.all_tags_detected else (245, 190, 75))
        bx = x
        for tid in self.sim.configured_tag_ids:
            seen = tid in self.sim.detected_tags_ever
            live = tid in self.sim.active_tags and self.sim.effective_locked()
            bg = (40, 170, 85) if live else ((35, 125, 65) if seen else (145, 48, 48))
            badge = pygame.Rect(bx, y, 42, 20)
            pygame.draw.rect(self.screen, bg, badge, border_radius=4)
            ts = self.font_tiny.render(f'ID {tid}', True, (255, 255, 255))
            self.screen.blit(ts, ts.get_rect(center=badge.center))
            bx += 48
            if bx + 42 > x + w:
                bx = x
                y += 24
        y += 28

        header('SIMULATED ROVER')
        X, Y = to_rulebook(self.sim.x, self.sim.y, self.W)
        hdg = math.degrees(self.sim.yaw) % 360.0
        kv('Coordinates:', f'X={X:5.2f}m  Y={Y:5.2f}m')
        kv('Zone:', zone_of(X, Y, self.cfg))
        kv('Heading:', f'{hdg:5.1f} deg CCW')
        kv('Move Status:', self.sim.movement_status)
        kv('Distance:', f'{self.sim.distance_travelled:6.2f} m')
        kv('Sim Speed:', f'{self.sim.linear_speed * self.sim.speed_scale:.2f} m/s ({self.sim.speed_scale:.2f}x)')
        kv('Obstacles:', f'{len(self.planner.obstacles)}')
        if not self.sim.test_mode and self.sim.cam_pose is not None:
            cX, cY = to_rulebook(self.sim.cam_pose[0], self.sim.cam_pose[1], self.W)
            kv('Webcam Fix:', f'X={cX:4.2f} Y={cY:4.2f}', (95, 215, 205))

        y += 8
        header('CONTROLS')
        bw = (w - 10) // 2
        can_start = self.sim.test_mode or self.sim.all_tags_detected
        start_lbl = 'Start' if self.sim.state != 'PAUSED_USER' else 'Resume'
        self._draw_button(pygame.Rect(x, y, bw, 32), start_lbl, self.sim.start,
                          bg=(40, 145, 85), disabled=not can_start)
        pause_lbl = 'Resume' if self.sim.state == 'PAUSED_USER' else 'Pause'
        self._draw_button(pygame.Rect(x + bw + 10, y, bw, 32), pause_lbl, self.sim.toggle_pause,
                          bg=(175, 130, 35),
                          disabled=self.sim.state not in ('RUNNING', 'PAUSED_USER', 'PAUSED_LOST_LOC'))
        y += 40

        self._draw_button(pygame.Rect(x, y, bw, 32), 'Reset', lambda: self.sim.reset(keep_tags=True),
                          bg=(65, 105, 165))
        self._draw_button(pygame.Rect(x + bw + 10, y, bw, 32), 'Stop', self.sim.stop,
                          bg=(175, 58, 58))
        y += 42

        # Speed row
        sp_w = 56
        self._draw_button(pygame.Rect(x, y, sp_w, 28), 'Spd -', lambda: self.sim.adjust_speed(-0.25))
        sp_lbl = self.font_body.render(f'Speed: {self.sim.speed_scale:.2f}x', True, (225, 232, 240))
        self.screen.blit(sp_lbl, sp_lbl.get_rect(center=(x + w // 2, y + 14)))
        self._draw_button(pygame.Rect(x + w - sp_w, y, sp_w, 28), 'Spd +', lambda: self.sim.adjust_speed(0.25))
        y += 38

        # Obstacle tool selector
        tw = (w - 16) // 3
        self._draw_button(pygame.Rect(x, y, tw, 28), 'Rock',
                          lambda: setattr(self, 'obstacle_tool', 'rock'),
                          active=(self.obstacle_tool == 'rock'))
        self._draw_button(pygame.Rect(x + tw + 8, y, tw, 28), 'Crater',
                          lambda: setattr(self, 'obstacle_tool', 'crater'),
                          active=(self.obstacle_tool == 'crater'))
        self._draw_button(pygame.Rect(x + 2 * (tw + 8), y, tw, 28), 'Remove',
                          lambda: setattr(self, 'obstacle_tool', 'remove'),
                          active=(self.obstacle_tool == 'remove'))
        y += 36

        if self.sim.test_mode:
            self._draw_button(pygame.Rect(x, y, bw, 28), 'Clear Obs', self.planner.clear)
            self._draw_button(pygame.Rect(x + bw + 10, y, bw, 28),
                              'Restore Loc' if self.sim.sim_loc_loss else 'Sim Loc Loss',
                              self.sim.toggle_test_loc_loss,
                              bg=(175, 65, 55) if not self.sim.sim_loc_loss else (40, 150, 85))
        else:
            self._draw_button(pygame.Rect(x, y, w, 28), 'Clear All Obstacles', self.planner.clear)

    def _draw_bottom_bar(self):
        y = self.TOP_BAR_H + self.map_h
        pygame.draw.rect(self.screen, (24, 28, 36), (0, y, self.win_w, self.BOT_BAR_H))
        pygame.draw.line(self.screen, (52, 60, 74), (0, y), (self.win_w, y), 1)
        hint = ('Map Click: Left=Add/Tool  Right=Remove Obstacle  |  '
                'Keys: [S]tart [Space/P]ause [R]eset [X]Stop [+/-]Speed [C]lear [Q]uit')
        if self.sim.test_mode:
            hint += ' [L]ocLoss'
        surf = self.font_tiny.render(hint, True, (170, 178, 192))
        self.screen.blit(surf, (14, y + 8))

    def render(self, now):
        """Render the complete Pygame simulation window."""
        self.screen.fill((36, 42, 52))
        self._draw_top_bar()
        self._draw_arena(now)
        self._draw_sidebar()
        self._draw_bottom_bar()
        pygame.display.flip()

    def close(self):
        if PYGAME_AVAILABLE and pygame.get_init():
            pygame.quit()
