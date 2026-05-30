import pygame
import heapq
import random
import math
import time
import sys

# =========================================================
# SETTINGS
# =========================================================

ROWS      = 15
COLS      = 20
CELL      = 38
MARGIN    = 2
PANEL_W   = 240
WIN_W     = COLS * (CELL + MARGIN) + MARGIN + PANEL_W
WIN_H     = ROWS * (CELL + MARGIN) + MARGIN + 60
FPS       = 8

# =========================================================
# COLORS
# =========================================================

BG        = (15,  17,  26)
C_EMPTY   = (35,  38,  55)
C_WALL    = (150, 40,  40)
C_PKG     = (60,  190, 100)
C_GOAL    = (40,  110, 200)
C_PATH    = (80,  130, 220, 80)
C_DRONE   = (255, 210, 50)
C_VISITED = (30,  65,  85)
C_PANEL   = (20,  23,  36)
C_WHITE   = (255, 255, 255)
C_DIM     = (120, 130, 160)
C_GREEN   = (60,  210, 120)
C_YELLOW  = (255, 200, 50)
C_RED     = (220, 70,  70)
BTN_N     = (45,  50,  75)
BTN_H     = (65,  72, 105)
BTN_A     = (55, 120, 190)

# =========================================================
# GRID  (0=empty, 1=wall, 2=package, 3=goal)
# =========================================================

def make_grid():
    grid = [[0] * COLS for _ in range(ROWS)]

    # Random walls
    for r in range(ROWS):
        for c in range(COLS):
            if random.random() < 0.15:
                grid[r][c] = 1

    # Clear drone start
    for dr in range(-1, 2):
        for dc in range(-1, 2):
            rr, cc = 1 + dr, 1 + dc
            if 0 <= rr < ROWS and 0 <= cc < COLS:
                grid[rr][cc] = 0

    # Place package and goal
    def place(val):
        while True:
            r = random.randint(1, ROWS - 2)
            c = random.randint(1, COLS - 2)
            if grid[r][c] == 0:
                grid[r][c] = val
                return (r, c)

    pkg  = place(2)
    goal = place(3)
    return grid, pkg, goal

# =========================================================
# A*  (CO2)
# =========================================================

def astar(grid, start, end):
    h = lambda a, b: abs(a[0]-b[0]) + abs(a[1]-b[1])
    heap = [(h(start, end), 0, start, [start])]
    seen = {}
    while heap:
        f, g, cur, path = heapq.heappop(heap)
        if cur == end:
            return path
        if seen.get(cur, 9e9) <= g:
            continue
        seen[cur] = g
        for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            nr, nc = cur[0]+dr, cur[1]+dc
            if 0 <= nr < ROWS and 0 <= nc < COLS and grid[nr][nc] != 1:
                ng = g + 1
                heapq.heappush(heap, (ng + h((nr,nc), end), ng, (nr,nc), path+[(nr,nc)]))
    return []

# =========================================================
# BUTTON
# =========================================================

class Btn:
    def __init__(self, x, y, w, h, label):
        self.rect  = pygame.Rect(x, y, w, h)
        self.label = label
        self.hover = False

    def draw(self, surf, font):
        col = BTN_H if self.hover else BTN_N
        pygame.draw.rect(surf, col, self.rect, border_radius=6)
        t = font.render(self.label, True, C_WHITE)
        surf.blit(t, t.get_rect(center=self.rect.center))

    def update(self, pos): self.hover = self.rect.collidepoint(pos)
    def hit(self, pos):    return self.rect.collidepoint(pos)

# =========================================================
# HELPERS
# =========================================================

def crect(r, c):
    return pygame.Rect(
        MARGIN + c * (CELL + MARGIN),
        MARGIN + r * (CELL + MARGIN) + 60,
        CELL, CELL
    )

def draw_text(surf, font, msg, color, x, y):
    surf.blit(font.render(msg, True, color), (x, y))

# =========================================================
# MAIN
# =========================================================

def main():
    pygame.init()
    screen = pygame.display.set_mode((WIN_W, WIN_H))
    pygame.display.set_caption("Drone Delivery — Warehouse AI")
    clock  = pygame.time.Clock()
    font   = pygame.font.SysFont("segoeui", 14)
    font_b = pygame.font.SysFont("segoeui", 16, bold=True)

    px = COLS * (CELL + MARGIN) + MARGIN
    bx = px + 16
    bw, bh = 208, 34

    btn_go    = Btn(bx, WIN_H - 160, bw, bh, "▶ Start")
    btn_step  = Btn(bx, WIN_H - 116, bw, bh, "⏭ Step")
    btn_reset = Btn(bx, WIN_H -  72, bw, bh, "↺ Reset")
    btns = [btn_go, btn_step, btn_reset]

    # ── State ─────────────────────────────────
    def reset():
        grid, pkg, goal = make_grid()
        return dict(
            grid    = grid,
            drone   = (1, 1),
            pkg     = pkg,
            goal    = goal,
            path    = [],
            visited = set(),
            battery = 100.0,
            steps   = 0,
            phase   = "to_pkg",   # to_pkg → to_goal → done
            running = False,
            log     = ["Ready. Press Start."],
        )

    S = reset()

    def plan():
        # CO2: A* to package, then package to goal
        if S["phase"] == "to_pkg":
            p = astar(S["grid"], S["drone"], S["pkg"])
            S["log"] = [f"A* → package  ({len(p)} steps)"]
        else:
            p = astar(S["grid"], S["drone"], S["goal"])
            S["log"] = [f"A* → goal  ({len(p)} steps)"]
        S["path"] = p[1:] if p else []
        if not p:
            S["log"] = ["No path found!"]

    def step():
        if S["phase"] == "done":
            return
        if not S["path"]:
            plan()
            return
        nxt = S["path"].pop(0)
        S["visited"].add(S["drone"])
        S["drone"]   = nxt
        S["battery"] = max(0, S["battery"] - 1.5)
        S["steps"]  += 1

        # Reached package
        if S["phase"] == "to_pkg" and S["drone"] == S["pkg"]:
            S["grid"][S["pkg"][0]][S["pkg"][1]] = 0
            S["phase"] = "to_goal"
            S["log"]   = ["Picked up package!", "Heading to goal…"]
            plan()

        # Reached goal
        elif S["phase"] == "to_goal" and S["drone"] == S["goal"]:
            S["phase"]   = "done"
            S["running"] = False
            S["log"]     = [f"Delivered! {S['steps']} steps",
                            f"Battery left: {S['battery']:.0f}%"]
            btn_go.label = "▶ Start"

    # ── Loop ──────────────────────────────────
    last = time.time()

    while True:
        mp = pygame.mouse.get_pos()
        for b in btns: b.update(mp)

        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                pygame.quit(); sys.exit()

            if ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:

                if btn_go.hit(mp):
                    if S["phase"] == "done":
                        S = reset()
                    else:
                        if not S["path"]: plan()
                        S["running"] = not S["running"]
                        btn_go.label = "⏸ Pause" if S["running"] else "▶ Resume"

                elif btn_step.hit(mp):
                    S["running"] = False
                    btn_go.label = "▶ Resume"
                    if not S["path"]: plan()
                    step()

                elif btn_reset.hit(mp):
                    S = reset()
                    btn_go.label = "▶ Start"

        # Auto step
        now = time.time()
        if S["running"] and S["phase"] != "done" and now - last >= 1/FPS:
            last = now
            step()

        # ── Draw ──────────────────────────────
        screen.fill(BG)

        # Header
        pygame.draw.rect(screen, C_PANEL, (0, 0, WIN_W, 58))
        draw_text(screen, font_b,
                  "Drone Delivery — Warehouse AI",
                  C_WHITE, 14, 10)
        draw_text(screen, font,
                  f"Phase: {S['phase']}   Steps: {S['steps']}   Battery: {S['battery']:.0f}%",
                  C_DIM, 14, 36)

        # Path overlay
        path_surf = pygame.Surface((CELL, CELL), pygame.SRCALPHA)
        path_surf.fill(C_PATH)
        for (r, c) in S["path"]:
            screen.blit(path_surf, crect(r, c).topleft)

        # Grid cells
        for r in range(ROWS):
            for c in range(COLS):
                v    = S["grid"][r][c]
                pos  = (r, c)
                col  = (C_WALL    if v == 1 else
                        C_PKG     if v == 2 else
                        C_GOAL    if v == 3 else
                        C_VISITED if pos in S["visited"] else
                        C_EMPTY)
                pygame.draw.rect(screen, col, crect(r, c), border_radius=3)

        # Drone
        dr, dc = S["drone"]
        rc = crect(dr, dc)
        cx, cy = rc.centerx, rc.centery
        col = (255, 140, 40) if S["phase"] == "to_goal" else C_DRONE
        for ang in [45, 135, 225, 315]:
            rad = math.radians(ang)
            pygame.draw.line(screen, col, (cx,cy),
                             (int(cx+16*math.cos(rad)), int(cy+16*math.sin(rad))), 3)
            pygame.draw.circle(screen, C_WHITE,
                               (int(cx+16*math.cos(rad)), int(cy+16*math.sin(rad))), 3)
        pygame.draw.ellipse(screen, col, rc.inflate(-8,-8))
        pygame.draw.ellipse(screen, C_WHITE, rc.inflate(-8,-8), 2)

        # Battery bar
        bw_ = CELL - 4
        bat = S["battery"] / 100
        bc  = C_GREEN if bat > .5 else C_YELLOW if bat > .2 else C_RED
        pygame.draw.rect(screen, (30,30,45), (rc.x+2, rc.y-7, bw_, 5))
        pygame.draw.rect(screen, bc,         (rc.x+2, rc.y-7, int(bw_*bat), 5))

        # Panel
        pygame.draw.rect(screen, C_PANEL, (px, 0, PANEL_W, WIN_H))
        pygame.draw.line(screen, (40,44,62), (px,0),(px,WIN_H), 2)

        y = 16
        def pt(msg, col=C_WHITE, bf=False):
            nonlocal y
            f = font_b if bf else font
            screen.blit(f.render(msg, True, col), (px+16, y))
            y += 22

        pt("DRONE INFO", C_WHITE, True); y += 4
        bat_c = C_GREEN if S["battery"]>50 else C_YELLOW if S["battery"]>20 else C_RED
        pt(f"Battery : {S['battery']:.0f}%", bat_c)
        pt(f"Steps   : {S['steps']}")
        pt(f"Cargo   : {'Package' if S['phase']=='to_goal' else 'Empty'}",
           C_GREEN if S["phase"]=="to_goal" else C_DIM)
        pt(f"Path    : {len(S['path'])} left", C_DIM)
        y += 8

        pt("LOG", C_WHITE, True); y += 4
        for line in S["log"]:
            pt(line, C_DIM)
        y += 8

        pt("LEGEND", C_WHITE, True); y += 4
        for col, name in [
            (C_PKG,     "Package"),
            (C_GOAL,    "Delivery zone"),
            (C_WALL,    "Wall"),
            (C_VISITED, "Visited"),
        ]:
            pygame.draw.rect(screen, col, (px+16, y+2, 14, 12), border_radius=2)
            screen.blit(font.render(name, True, C_DIM), (px+36, y))
            y += 18

        for b in btns: b.draw(screen, font)

        pygame.display.flip()
        clock.tick(120)


if __name__ == "__main__":
    main()
