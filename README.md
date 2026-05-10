# Planificació de Trajectòries de Cobertura per a Robots Aspiradors

Emulador de trajectòries de cobertura per a robots aspiradors circulars.
Implementa i compara algoritmes de cobertura en entorns 2D amb obstacles.

## Estructura del projecte

```
.
├── core/
│   ├── environment.py      # Càrrega d'entorns JSON, geometria Shapely
│   ├── robot.py            # Model cinemàtic unicycle, estat del robot
│   ├── coverage_grid.py    # Graella numpy, fracció de cobertura
│   ├── collision.py        # Detecció de col·lisió robot–parets/obstacles
│   └── simulator.py        # Bucle de simulació, escriptura del fitxer .out
├── algorithms/
│   ├── base.py             # BaseAlgorithm ABC + AlgorithmDone
│   ├── __init__.py         # Auto-descobriment d'algoritmes
│   └── boustrophedon.py    # Algoritme zigzag/lawnmower
├── environments/
│   ├── simple_room.json        # Habitació rectangular 3×2 m
│   ├── room_with_obstacles.json # Habitació 4×3 m amb 2 obstacles
│   └── l_shaped_room.json      # Habitació en forma de L
├── output/                 # Fitxers .out generats per la simulació
├── run_simulation.py       # Punt d'entrada CLI
├── visualize.ipynb         # Notebook: carrega .out → vídeo animat
└── requirements.txt
```

## Instal·lació

### 1. Crear i activar l'entorn virtual

**Windows (PowerShell):**
```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
```

**macOS / Linux:**
```bash
python -m venv .venv
source .venv/bin/activate
```

### 2. Instal·lar dependències

```bash
pip install -r requirements.txt
```

## Ús

### Llistar algoritmes disponibles

```bash
python run_simulation.py --list-algorithms
```

### Executar una simulació

```bash
python run_simulation.py \
    --environment environments/simple_room.json \
    --algorithm boustrophedon \
    --output output/simple_room_boustrophedon.out
```

Paràmetres opcionals:

| Paràmetre | Defecte | Descripció |
|---|---|---|
| `--robot-radius` | 0.15 m | Radi del robot |
| `--grid-resolution` | 0.05 m | Mida de cel·la de la graella |
| `--dt` | 0.1 s | Pas de temps de la simulació |
| `--max-steps` | 100 000 | Màxim de passos (tall de seguretat) |

### Visualitzar resultats

Obrir `visualize.ipynb` amb Jupyter, ajustar la variable `OUT_FILE` i executar totes les cel·les:

```bash
jupyter notebook visualize.ipynb
```

Genera un vídeo animat integrat al notebook mostrant el robot netejant l'habitació.

## Entorns disponibles

| Fitxer | Dimensions | Obstacles | Cobertura obtinguda |
|---|---|---|---|
| `simple_room.json` | 3 × 2 m | Cap | 91.2 % |
| `room_with_obstacles.json` | 4 × 3 m | 2 (taula + moble) | 85.0 % |
| `l_shaped_room.json` | 4 × 4 m (forma L) | Cap | 91.0 % |

## Afegir un nou algoritme

Crear `algorithms/nom_algoritme.py` amb una subclasse de `BaseAlgorithm`:

```python
from algorithms.base import BaseAlgorithm, AlgorithmDone
from core.robot import RobotState
from core.coverage_grid import CoverageGrid
from core.environment import Environment

class NomAlgorithm(BaseAlgorithm):
    name = "nom_algoritme"

    def __init__(self, environment: Environment, robot_radius: float, **kwargs):
        super().__init__(environment, robot_radius, **kwargs)
        # inicialitzar lògica de planificació

    def next_action(self, state: RobotState, grid: CoverageGrid, env: Environment) -> tuple[float, float]:
        # retorna (velocitat_lineal, velocitat_angular)
        # aixecar AlgorithmDone quan s'ha acabat
        raise AlgorithmDone

    def on_collision(self, state: RobotState, grid: CoverageGrid, env: Environment) -> None:
        pass  # opcional: gestió de col·lisions
```

L'algoritme apareixerà automàticament a `--list-algorithms` sense cap altre canvi.

## Format del fitxer .out

Capçalera de metadades seguida d'una línia per pas de simulació:

```
# COVERAGE_PATH_PLANNER v1.0
# ENVIRONMENT simple_room
# ALGORITHM boustrophedon
# ROBOT_RADIUS 0.15
# ...
# END_HEADER
FRAME 0 X 0.250 Y 0.250 HEADING 0.0000 SPEED 0.000 DIRTY_CELLS 4:4,5:4 NEW_CELLS 4:4,5:4 COVERAGE 0.0012
```

## Dependències

- [Shapely](https://shapely.readthedocs.io/) ≥ 2.0 — geometria computacional
- [NumPy](https://numpy.org/) ≥ 1.24 — graella de cobertura
- [Matplotlib](https://matplotlib.org/) ≥ 3.7 — animació al notebook
- [Jupyter](https://jupyter.org/) ≥ 1.0 — visualitzador interactiu
