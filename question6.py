import tkinter as tk
from tkinter import ttk
import heapq
import random
import time
import math

# ==============================================================================
#  COLORS  (match the reference screenshot exactly)
# ==============================================================================
COLOR_EMPTY    = "#ffffff"
COLOR_WALL     = "#000000"
COLOR_START    = "#9900cc"    # purple
COLOR_GOAL     = "#0000bb"    # dark blue
COLOR_FRONTIER = "#ffff00"    # yellow
COLOR_VISITED  = "#add8e6"    # light blue
COLOR_PATH     = "#00bb00"    # green
COLOR_AGENT    = "#ff00ff"    # magenta  (agent dot while walking)
COLOR_GRID     = "#cccccc"
COLOR_BG       = "#f0f0f0"
COLOR_BAR      = "#e0e0e0"

CELL = 26   # pixels per cell

# ==============================================================================
#  HEURISTICS
# ==============================================================================
def h_manhattan(a, b):
    return abs(a[0]-b[0]) + abs(a[1]-b[1])

def h_euclidean(a, b):
    return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)

def h_chebyshev(a, b):
    return max(abs(a[0]-b[0]), abs(a[1]-b[1]))

HEURISTICS = {"Manhattan": h_manhattan, "Euclidean": h_euclidean, "Chebyshev": h_chebyshev}

# ==============================================================================
#  SEARCH ALGORITHMS
# ==============================================================================
def neighbors(cell, grid, rows, cols):
    r, c = cell
    out = []
    for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
        nr, nc = r+dr, c+dc
        if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] == 0:
            out.append((nr, nc))
    return out

def build_path(came_from, goal):
    path, node = [], goal
    while node is not None:
        path.append(node)
        node = came_from[node]
    return path[::-1]

def run_astar(grid, start, goal, hfn, rows, cols):
    cnt = 0
    heap = [(hfn(start,goal), 0, cnt, start)]
    came_from = {start: None}
    g = {start: 0}
    visited, order = set(), []
    while heap:
        _, gcost, _, cur = heapq.heappop(heap)
        if cur in visited: continue
        visited.add(cur); order.append(cur)
        if cur == goal: return build_path(came_from, goal), visited, order
        for nb in neighbors(cur, grid, rows, cols):
            ng = gcost + 1
            if nb not in g or ng < g[nb]:
                g[nb] = ng; came_from[nb] = cur; cnt += 1
                heapq.heappush(heap, (ng + hfn(nb,goal), ng, cnt, nb))
    return None, visited, order

def run_gbfs(grid, start, goal, hfn, rows, cols):
    cnt = 0
    heap = [(hfn(start,goal), cnt, start)]
    came_from = {start: None}
    visited, order = set(), []
    while heap:
        _, _, cur = heapq.heappop(heap)
        if cur in visited: continue
        visited.add(cur); order.append(cur)
        if cur == goal: return build_path(came_from, goal), visited, order
        for nb in neighbors(cur, grid, rows, cols):
            if nb not in visited and nb not in came_from:
                came_from[nb] = cur; cnt += 1
                heapq.heappush(heap, (hfn(nb,goal), cnt, nb))
    return None, visited, order

# ==============================================================================
#  APPLICATION
# ==============================================================================
class App:
    def __init__(self, root):
        self.root = root
        self.root.title("AI Pathfinder - Informed Search")
        self.root.configure(bg=COLOR_BG)

        # grid state
        self.rows  = 22
        self.cols  = 22
        self.grid  = [[0]*self.cols for _ in range(self.rows)]
        self.start = (2,  2)
        self.goal  = (19, 19)

        # UI vars
        self.tool     = "wall"
        self.alg_var  = tk.StringVar(value="A*")
        self.heur_var = tk.StringVar(value="Manhattan")
        self.dens_var = tk.DoubleVar(value=0.30)
        self.dyn_var  = tk.BooleanVar(value=False)
        self.prob_var = tk.DoubleVar(value=0.05)

        # runtime
        self.running      = False
        self.walk_job     = None
        self.agent_pos    = None
        self.current_path = []
        self.path_index   = 0

        # metrics
        self.m_visited = 0
        self.m_cost    = 0
        self.m_time    = 0.0

        self._build_ui()
        self._redraw()

    # --------------------------------------------------------------------------
    #  BUILD UI
    # --------------------------------------------------------------------------
    def _build_ui(self):
        # Top row: canvas + panel
        top = tk.Frame(self.root, bg=COLOR_BG)
        top.pack(fill=tk.BOTH, expand=True)

        # Canvas (left)
        wrap = tk.Frame(top, bg="#888", bd=1, relief="sunken")
        wrap.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=4, pady=4)
        self.canvas = tk.Canvas(wrap, bg=COLOR_EMPTY, highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<Button-1>",  self._click)
        self.canvas.bind("<B1-Motion>", self._drag)

        # Panel (right) – scrollable so buttons are never clipped
        rp_outer = tk.Frame(top, bg=COLOR_BG, width=210)
        rp_outer.pack(side=tk.RIGHT, fill=tk.Y, padx=(0,4), pady=4)
        rp_outer.pack_propagate(False)

        rp_canvas = tk.Canvas(rp_outer, bg=COLOR_BG, highlightthickness=0, width=210)
        rp_scroll = tk.Scrollbar(rp_outer, orient="vertical", command=rp_canvas.yview)
        rp_canvas.configure(yscrollcommand=rp_scroll.set)
        rp_scroll.pack(side=tk.RIGHT, fill=tk.Y)
        rp_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        rp = tk.Frame(rp_canvas, bg=COLOR_BG)
        rp_win = rp_canvas.create_window((0, 0), window=rp, anchor="nw")

        def _on_frame_cfg(e):
            rp_canvas.configure(scrollregion=rp_canvas.bbox("all"))
        def _on_canvas_cfg(e):
            rp_canvas.itemconfig(rp_win, width=e.width)
        rp.bind("<Configure>", _on_frame_cfg)
        rp_canvas.bind("<Configure>", _on_canvas_cfg)

        # mousewheel scroll
        def _mousewheel(e):
            rp_canvas.yview_scroll(int(-1*(e.delta/120)), "units")
        rp_canvas.bind_all("<MouseWheel>", _mousewheel)

        self._panel(rp)

        # Bottom bar
        self._statusbar()

    def _panel(self, p):
        def sec(txt):
            tk.Label(p, text=txt, bg=COLOR_BG, font=("Arial",9,"bold"),
                     anchor="w").pack(fill=tk.X, padx=5, pady=(8,1))

        def btn(txt, cmd, bg):
            tk.Button(p, text=txt, command=cmd, bg=bg, fg="white",
                      activebackground=bg, activeforeground="white",
                      font=("Arial",9,"bold"), relief="raised",
                      cursor="hand2", pady=4).pack(fill=tk.X, padx=5, pady=2)

        # Grid Size
        sec("Grid Size:")
        r1 = tk.Frame(p, bg=COLOR_BG); r1.pack(fill=tk.X, padx=5, pady=1)
        tk.Label(r1, text="Rows", bg=COLOR_BG, font=("Arial",9)).pack(side=tk.LEFT)
        self.sv_r = tk.IntVar(value=self.rows)
        tk.Spinbox(r1, from_=5, to=40, textvariable=self.sv_r, width=4,
                   font=("Arial",9)).pack(side=tk.LEFT, padx=3)
        tk.Label(r1, text="Cols", bg=COLOR_BG, font=("Arial",9)).pack(side=tk.LEFT, padx=(6,0))
        self.sv_c = tk.IntVar(value=self.cols)
        tk.Spinbox(r1, from_=5, to=50, textvariable=self.sv_c, width=4,
                   font=("Arial",9)).pack(side=tk.LEFT, padx=3)
        btn("Apply Grid Size", self._apply_size, "#666666")

        # Node Controls
        sec("Node Controls:")
        btn("Set Start Node",    lambda: self._set_tool("start"), "#9900cc")
        btn("Set Target Node",   lambda: self._set_tool("goal"),  "#0000bb")
        btn("Place/Remove Wall", lambda: self._set_tool("wall"),  "#222222")
        btn("Clear Grid",        self._clear_grid,                "#cc0000")

        # Random Map
        sec("Random Map:")
        dr = tk.Frame(p, bg=COLOR_BG); dr.pack(fill=tk.X, padx=5, pady=1)
        tk.Label(dr, text="Density:", bg=COLOR_BG, font=("Arial",9)).pack(side=tk.LEFT)
        self.dens_lbl = tk.Label(dr, text="0.30", bg=COLOR_BG, font=("Arial",9))
        self.dens_lbl.pack(side=tk.RIGHT)
        tk.Scale(p, from_=0.05, to=0.70, resolution=0.05, variable=self.dens_var,
                 orient=tk.HORIZONTAL, bg=COLOR_BG, highlightthickness=0,
                 showvalue=False, length=185,
                 command=lambda v: self.dens_lbl.config(text=f"{float(v):.2f}")
                 ).pack(padx=5)
        btn("Generate Random Map", self._random_map, "#666666")

        # Algorithm
        sec("Algorithm:")
        ttk.Combobox(p, textvariable=self.alg_var, values=["A*","GBFS"],
                     state="readonly", font=("Arial",9)).pack(fill=tk.X, padx=5, pady=2)

        # Heuristic
        sec("Heuristic:")
        ttk.Combobox(p, textvariable=self.heur_var, values=list(HEURISTICS),
                     state="readonly", font=("Arial",9)).pack(fill=tk.X, padx=5, pady=2)

        # Dynamic Mode
        sec("Dynamic Mode:")
        tk.Checkbutton(p, text="Enable Dynamic Obstacles", variable=self.dyn_var,
                       bg=COLOR_BG, font=("Arial",9), activebackground=COLOR_BG
                       ).pack(anchor="w", padx=5)
        pr = tk.Frame(p, bg=COLOR_BG); pr.pack(fill=tk.X, padx=5, pady=1)
        tk.Label(pr, text="Spawn Prob:", bg=COLOR_BG, font=("Arial",9)).pack(side=tk.LEFT)
        self.prob_lbl = tk.Label(pr, text="0.050", bg=COLOR_BG, font=("Arial",9))
        self.prob_lbl.pack(side=tk.RIGHT)
        tk.Scale(p, from_=0.005, to=0.10, resolution=0.005, variable=self.prob_var,
                 orient=tk.HORIZONTAL, bg=COLOR_BG, highlightthickness=0,
                 showvalue=False, length=185,
                 command=lambda v: self.prob_lbl.config(text=f"{float(v):.3f}")
                 ).pack(padx=5)

        # Action buttons  -- always visible
        tk.Frame(p, bg="#bbbbbb", height=2).pack(fill=tk.X, padx=5, pady=8)
        tk.Button(p, text="▶  Start Search", command=self._start_search,
                  bg="#cc0000", fg="white", activebackground="#aa0000",
                  activeforeground="white", font=("Arial",10,"bold"),
                  relief="raised", cursor="hand2", pady=7
                  ).pack(fill=tk.X, padx=5, pady=3)
        tk.Button(p, text="■  Stop Search", command=self._stop,
                  bg="#ff8800", fg="white", activebackground="#dd6600",
                  activeforeground="white", font=("Arial",10,"bold"),
                  relief="raised", cursor="hand2", pady=7
                  ).pack(fill=tk.X, padx=5, pady=3)
        tk.Frame(p, bg="#bbbbbb", height=2).pack(fill=tk.X, padx=5, pady=4)

        # Status
        sec("Search Status:")
        self.status_var = tk.StringVar(value="Ready")
        tk.Label(p, textvariable=self.status_var, bg=COLOR_BG, font=("Arial",9),
                 fg="#333333", wraplength=185, justify=tk.LEFT
                 ).pack(anchor="w", padx=5, pady=2)

    def _statusbar(self):
        bar = tk.Frame(self.root, bg=COLOR_BAR, relief="sunken", bd=1, height=54)
        bar.pack(side=tk.BOTTOM, fill=tk.X)
        bar.pack_propagate(False)

        # Metrics
        mf = tk.Frame(bar, bg=COLOR_BAR); mf.pack(side=tk.LEFT, padx=12, pady=4)
        tk.Label(mf, text="📊 Metrics", bg=COLOR_BAR,
                 font=("Arial",9,"bold")).pack(anchor="w")
        self.lbl_met = tk.Label(mf,
            text="Nodes Visited: 0     Path Cost: 0     Exec Time: 0.0 ms",
            bg=COLOR_BAR, font=("Arial",9))
        self.lbl_met.pack(anchor="w")

        tk.Frame(bar, bg="#aaaaaa", width=1).pack(side=tk.LEFT, fill=tk.Y, padx=8, pady=4)

        # Legend
        lf = tk.Frame(bar, bg=COLOR_BAR); lf.pack(side=tk.LEFT, padx=4, pady=4)
        tk.Label(lf, text="📋 Legend", bg=COLOR_BAR,
                 font=("Arial",9,"bold")).pack(anchor="w")
        lr = tk.Frame(lf, bg=COLOR_BAR); lr.pack(anchor="w")
        for col, name in [(COLOR_START,"Start"),(COLOR_GOAL,"Target"),
                          (COLOR_WALL,"Wall"),(COLOR_FRONTIER,"Frontier"),
                          (COLOR_VISITED,"Visited"),(COLOR_PATH,"Path")]:
            tk.Label(lr, bg=col, width=2, relief="solid", bd=1
                     ).pack(side=tk.LEFT, padx=(4,1))
            tk.Label(lr, text=name, bg=COLOR_BAR,
                     font=("Arial",8)).pack(side=tk.LEFT, padx=(0,8))

    # --------------------------------------------------------------------------
    #  DRAWING
    # --------------------------------------------------------------------------
    def _redraw(self, visited=None, frontier=None, path=None):
        self.canvas.delete("all")
        visited  = visited  or set()
        frontier = frontier or set()
        path_idx = {c: i for i, c in enumerate(path)} if path else {}
        path_set = set(path_idx)

        for r in range(self.rows):
            for c in range(self.cols):
                x1, y1 = c*CELL, r*CELL
                cell = (r, c)

                if   cell == self.start:                             fill = COLOR_START
                elif cell == self.goal:                              fill = COLOR_GOAL
                elif cell in path_set and cell not in (self.start, self.goal): fill = COLOR_PATH
                elif cell == self.agent_pos and cell not in (self.start, self.goal): fill = COLOR_AGENT
                elif self.grid[r][c] == 1:                           fill = COLOR_WALL
                elif cell in frontier:                               fill = COLOR_FRONTIER
                elif cell in visited:                                fill = COLOR_VISITED
                else:                                                fill = COLOR_EMPTY

                self.canvas.create_rectangle(
                    x1, y1, x1+CELL, y1+CELL,
                    fill=fill, outline=COLOR_GRID, width=1)

                if cell in path_idx and cell not in (self.start, self.goal):
                    self.canvas.create_text(
                        x1+CELL//2, y1+CELL//2,
                        text=str(path_idx[cell]),
                        font=("Arial",6), fill="black")

        self.canvas.config(width=self.cols*CELL, height=self.rows*CELL)

    def _update_metrics(self):
        self.lbl_met.config(
            text=f"Nodes Visited: {self.m_visited}     "
                 f"Path Cost: {self.m_cost}     "
                 f"Exec Time: {self.m_time:.1f} ms")

    # --------------------------------------------------------------------------
    #  MOUSE
    # --------------------------------------------------------------------------
    def _set_tool(self, t): self.tool = t

    def _get_cell(self, event):
        c, r = event.x // CELL, event.y // CELL
        if 0 <= r < self.rows and 0 <= c < self.cols:
            return (r, c)
        return None

    def _click(self, event):
        cell = self._get_cell(event)
        if cell: self._apply(cell)

    def _drag(self, event):
        cell = self._get_cell(event)
        if cell: self._apply(cell)

    def _apply(self, cell):
        r, c = cell
        if self.tool == "wall":
            if cell not in (self.start, self.goal):
                self.grid[r][c] = 1 - self.grid[r][c]
        elif self.tool == "start":
            self.grid[self.start[0]][self.start[1]] = 0
            self.start = cell; self.grid[r][c] = 0
        elif self.tool == "goal":
            self.grid[self.goal[0]][self.goal[1]] = 0
            self.goal = cell; self.grid[r][c] = 0
        self._redraw()

    # --------------------------------------------------------------------------
    #  MAP CONTROLS
    # --------------------------------------------------------------------------
    def _clear_grid(self):
        self._stop()
        self.grid = [[0]*self.cols for _ in range(self.rows)]
        self.agent_pos = None
        self._redraw()
        self.status_var.set("Grid cleared.")

    def _random_map(self):
        self._stop()
        d = self.dens_var.get()
        for r in range(self.rows):
            for c in range(self.cols):
                self.grid[r][c] = 0 if (r,c) in (self.start,self.goal) \
                                   else (1 if random.random() < d else 0)
        self.agent_pos = None
        self._redraw()
        self.status_var.set("Random map generated.")

    def _apply_size(self):
        self._stop()
        self.rows = self.sv_r.get()
        self.cols = self.sv_c.get()
        self.grid = [[0]*self.cols for _ in range(self.rows)]
        self.start = (1, 1)
        self.goal  = (self.rows-2, self.cols-2)
        self.agent_pos = None
        self._redraw()
        self.status_var.set(f"Grid resized to {self.rows}×{self.cols}.")

    # --------------------------------------------------------------------------
    #  SEARCH & ANIMATION
    # --------------------------------------------------------------------------
    def _start_search(self):
        self._stop()
        self.agent_pos = self.start
        alg = self.alg_var.get()
        hfn = HEURISTICS[self.heur_var.get()]
        fn  = run_astar if alg == "A*" else run_gbfs

        self.status_var.set(f"Running {alg} ({self.heur_var.get()})…")
        self.root.update_idletasks()

        t0 = time.perf_counter()
        path, visited, order = fn(self.grid, self.start, self.goal, hfn, self.rows, self.cols)
        elapsed = (time.perf_counter() - t0) * 1000

        self.m_visited = len(visited)
        self.m_time    = elapsed
        self.m_cost    = (len(path)-1) if path else 0
        self._update_metrics()

        if path is None:
            self.status_var.set("No path found!")
            self._redraw(visited=visited)
            return

        self.status_var.set(f"Path found! Cost={self.m_cost}, Nodes={self.m_visited}")
        self.running = True
        self._anim_expand(visited, order, path)

    # animate node expansion
    def _anim_expand(self, visited, order, path):
        total = len(order)
        batch = max(1, total // 80)
        shown_v = set()
        shown_f = set()

        def step(i):
            if not self.running: return
            for cell in order[i: i+batch]:
                shown_v.add(cell)
                shown_f.discard(cell)
            # paint the next few as frontier (yellow)
            for cell in order[i+batch: i+batch*4]:
                if cell not in shown_v:
                    shown_f.add(cell)
            self._redraw(visited=shown_v, frontier=shown_f)
            if i+batch < total:
                self.root.after(25, lambda: step(i+batch))
            else:
                self._redraw(visited=shown_v, path=path)
                if self.running:
                    self.current_path = path
                    self.path_index   = 0
                    self.root.after(400, self._walk)

        step(0) if total else self._finish_anim(path)

    def _finish_anim(self, path):
        self._redraw(path=path)
        self.current_path = path
        self.path_index   = 0
        self.root.after(300, self._walk)

    # walk agent step by step
    def _walk(self):
        if not self.running: return
        if self.path_index >= len(self.current_path):
            self.status_var.set("✓ Goal Reached!")
            return

        self.agent_pos = self.current_path[self.path_index]
        self.path_index += 1
        self._redraw(path=self.current_path)

        # agent dot
        r, c = self.agent_pos
        x, y = c*CELL + CELL//2, r*CELL + CELL//2
        rad = CELL//2 - 3
        self.canvas.create_oval(x-rad, y-rad, x+rad, y+rad,
                                fill=COLOR_AGENT, outline="white", width=2)

        if self.dyn_var.get():
            self._spawn()

        self.walk_job = self.root.after(90, self._walk)

    # spawn one obstacle and re-plan if needed
    def _spawn(self):
        if random.random() > self.prob_var.get(): return
        free = [(r,c) for r in range(self.rows) for c in range(self.cols)
                if self.grid[r][c] == 0
                and (r,c) not in (self.start, self.goal, self.agent_pos)]
        if not free: return
        cell = random.choice(free)
        self.grid[cell[0]][cell[1]] = 1

        if cell in self.current_path[self.path_index:]:
            self.status_var.set("Obstacle! Re-planning…")
            hfn = HEURISTICS[self.heur_var.get()]
            fn  = run_astar if self.alg_var.get() == "A*" else run_gbfs
            new_path, _, _ = fn(self.grid, self.agent_pos, self.goal,
                                hfn, self.rows, self.cols)
            if new_path:
                self.current_path = new_path
                self.path_index   = 0
                self.m_cost       = len(new_path)-1
                self._update_metrics()
                self.status_var.set(f"Re-planned. Cost={self.m_cost}")
            else:
                self.status_var.set("No path after obstacle!")
                self.running = False

    def _stop(self):
        self.running = False
        if self.walk_job:
            self.root.after_cancel(self.walk_job)
            self.walk_job = None
        self.status_var.set("Stopped.")

# ==============================================================================
if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()