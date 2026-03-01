# 🤖 Dynamic Pathfinding Agent — Informed Search

A Python-based pathfinding visualizer that navigates a grid environment using **A\*** and **Greedy Best-First Search (GBFS)**, with real-time dynamic obstacle spawning and live re-planning.

---

##  Preview

| Feature | Description |
|---|---|
| 🟡 Yellow cells | Frontier — nodes currently being considered |
| 🔵 Light blue cells | Visited — nodes already expanded |
| 🟢 Green cells | Final path with step numbers |
| 🟣 Purple cell | Start node |
| 🔵 Dark blue cell | Goal / Target node |
| ⬛ Black cells | Walls / obstacles |
| 🟣 Magenta dot | Agent walking the path |

---

##  Features

- **A\* Search** — finds the guaranteed shortest path using `f(n) = g(n) + h(n)`
- **Greedy Best-First Search (GBFS)** — fast search using only `f(n) = h(n)`
- **3 Heuristics** — Manhattan, Euclidean, Chebyshev (selectable from GUI)
- **Dynamic Grid Sizing** — set any number of rows and columns
- **Interactive Map Editor** — click/drag to draw or erase walls
- **Random Map Generator** — adjustable obstacle density (5% to 70%)
- **Dynamic Obstacle Mode** — walls spawn mid-run; agent re-plans instantly if path is blocked
- **Step-by-step Animation** — watch nodes expand in real time
- **Live Metrics Dashboard** — nodes visited, path cost, execution time (ms)
- **No external libraries** — runs on pure Python standard library

---

##  How to Run

### Prerequisites

- Python **3.6 or higher**
- Tkinter (included with Python by default on Windows and macOS)

> On some Linux systems, Tkinter may need to be installed separately — see the note below.

---

### Step 1 — Clone the Repository

```bash
git clone https://github.com/your-username/dynamic-pathfinding-agent.git
cd dynamic-pathfinding-agent
```

---

### Step 2 — Run the Application

```bash
python pathfinding_agent.py
```

That's it. No `pip install` required.

---

### Linux — Install Tkinter if Missing

If you see an error like `ModuleNotFoundError: No module named 'tkinter'`, install it with:

```bash
# Ubuntu / Debian
sudo apt-get install python3-tk

# Fedora
sudo dnf install python3-tkinter

# Arch Linux
sudo pacman -S tk
```

Then run the script again.

---

### macOS — Using Homebrew Python

If you installed Python via Homebrew and Tkinter is missing:

```bash
brew install python-tk
```

---

##  How to Use

### 1. Set Up the Grid
- Use the **Rows** and **Cols** spinboxes to set grid dimensions
- Click **Apply Grid Size** to rebuild the grid

### 2. Build a Map
| Button | What it does |
|---|---|
| **Set Start Node** | Click any cell to move the start (purple) |
| **Set Target Node** | Click any cell to move the goal (dark blue) |
| **Place/Remove Wall** | Click or drag to toggle walls on/off |
| **Clear Grid** | Wipe all walls |
| **Generate Random Map** | Fill grid randomly at the chosen density |

### 3. Configure the Search
- Choose **Algorithm**: `A*` or `GBFS`
- Choose **Heuristic**: `Manhattan`, `Euclidean`, or `Chebyshev`

### 4. Run
- Click **▶ Start Search** — watch the search animate then the agent walk the path
- Click **■ Stop Search** — interrupt at any time

### 5. Dynamic Mode (Optional)
- Tick **Enable Dynamic Obstacles**
- Adjust the **Spawn Prob** slider (e.g. 0.05 = 5% chance per step)
- Start the search — obstacles will appear randomly while the agent moves
- If an obstacle blocks the path, the agent **automatically re-plans** from its current position

---

##  Project Structure

```
dynamic-pathfinding-agent/
│
├── pathfinding_agent.py    # Main application — all code in one file
└── README.md               # This file
```

---

##  Algorithm Details

### A\* Search
```
f(n) = g(n) + h(n)
```
- `g(n)` = actual cost from start to current node
- `h(n)` = estimated cost from current node to goal (heuristic)
- **Guarantees the shortest path** when using an admissible heuristic

### Greedy Best-First Search
```
f(n) = h(n)
```
- Only considers the heuristic — ignores actual travel cost
- **Faster** than A\* in many cases but **does not guarantee** the shortest path

### Heuristics

| Heuristic | Formula | Best for |
|---|---|---|
| Manhattan | `\|r1-r2\| + \|c1-c2\|` | Standard 4-directional grids  |
| Euclidean | `sqrt((r1-r2)² + (c1-c2)²)` | General distance estimation |
| Chebyshev | `max(\|r1-r2\|, \|c1-c2\|)` | 8-directional or diagonal movement |

---

##  Metrics Explained

| Metric | What it means |
|---|---|
| **Nodes Visited** | Total cells expanded during the search |
| **Path Cost** | Number of steps in the final path |
| **Exec Time (ms)** | Time taken to compute the path (excludes animation) |

---

##  Configuration Reference

| Control | Range | Default | Description |
|---|---|---|---|
| Rows | 5 – 40 | 22 | Grid height |
| Cols | 5 – 50 | 22 | Grid width |
| Density | 0.05 – 0.70 | 0.30 | Wall coverage for random map |
| Spawn Prob | 0.005 – 0.10 | 0.05 | Obstacle spawn chance per step |

---

## Re-Planning Logic

When dynamic obstacles are enabled:

1. At each agent step, a random number is generated
2. If it falls below the spawn probability, a wall is placed on a random free cell
3. The app checks if that wall is on the **remaining path ahead of the agent**
4. If **yes** → re-run the selected algorithm from the agent's current position
5. If **no** → agent continues unchanged (no wasted computation)
6. If re-planning finds no path → search stops with a status message

---

##  Requirements

```
Python >= 3.6
tkinter  (standard library — no install needed on Windows/macOS)
heapq    (standard library)
math     (standard library)
random   (standard library)
time     (standard library)
```

**No `requirements.txt` needed.** Zero external dependencies.

---

##  License

This project is licensed under the MIT License — feel free to use, modify, and distribute it.

---

##  Acknowledgements

- Algorithm theory based on the classic work by Peter Hart, Nils Nilsson, and Bertram Raphael (A\*, 1968)
- GUI built entirely with Python's built-in `tkinter` library
