"""Group-wide settings: members, stamp line, file paths, twist settings and viva overrides.

Every other module imports from here, so a live change at the viva is ONE edit in this file
(or a command-line flag of viva_check.py, which does not touch any file).
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent          # the OEL_Delivery_Agent folder
SRC = ROOT / "src"
sys.path.insert(0, str(ROOT))                           # so we can import the instructor's script
from oel_instance import stamp                          # noqa: E402  (given, never edited)

# ----------------------------------------------------------------------------- group
MEMBERS = [
    ("Raja Muhammad Abdussamie Tahir", "502890"),
    ("Arsal Zaheer", "534669"),
    ("M Usman", "502542"),
    ("Naveera Farhan", "502364"),
]
CMS_IDS = [cms for _, cms in MEMBERS]
STAMP = stamp(MEMBERS)                                  # printed on EVERY output

# ----------------------------------------------------------------------------- paths
DATA = ROOT / "data"
RESULTS = ROOT / "results"
TABLES = RESULTS / "tables"
FIGURES = RESULTS / "figures"
REPORT = ROOT / "report"
SUMMARY_JSON = RESULTS / "summary.json"                 # key numbers, used to fill the report
for _d in (DATA, TABLES, FIGURES, REPORT):
    _d.mkdir(parents=True, exist_ok=True)

EXPECTED_INSTANCE_ID = "c7ecfe06"                       # what our four CMS IDs produce
INSTANCE_JSON = DATA / f"instance_{EXPECTED_INSTANCE_ID}.json"
GRID_FILE = DATA / f"grid_{EXPECTED_INSTANCE_ID}.npy"
TWIST_FILE = DATA / f"twists_{EXPECTED_INSTANCE_ID}.json"

TERRAINS = ["road", "grass", "mud", "ford"]             # grid codes 0, 1, 2, 3
BLOCKED = -1                                            # grid code of a blocked cell

# ----------------------------------------------------------------------------- twists
# Our two ASSIGNED twists: fuel limit with charging stations, and teleport tunnels.
# Positions are generated in twists.py from an RNG seeded with the instance ID.
TWIST_SETTINGS = {
    "fuel_capacity": 50,        # moves per full tank (every walk or teleport uses 1 fuel)
    "n_stations": 4,            # charging stations
    "station_min_gap": 10,      # stations at least this far apart (Manhattan)
    "tunnel_pairs": 3,          # teleport tunnel pairs
    "tunnel_min_length": 15,    # the two ends of a tunnel are at least this far apart
    "tunnel_cost": 6,           # cost of one teleport
}

# Third twist (our proposal): carrying capacity. The vehicle holds at most K parcels and must
# return to the depot to reload. Parts A-C keep the two ASSIGNED twists only, so their numbers
# stay comparable; twist3.py runs the experiment with the twist OFF and ON.
CARRY_CAPACITY = 3

# ----------------------------------------------------------------------------- viva overrides
# Edit ONE value, then run:  py -3.14 src/viva_check.py      (or use its command-line flags)
STOP_OVERRIDES = {}             # stop index -> (row, col), e.g. {2: (20, 20)}; cell must be free
TERRAIN_COST_OVERRIDES = {}     # terrain -> cost, e.g. {"mud": 3}
TWIST_OVERRIDES = {}            # any TWIST_SETTINGS key -> value, e.g. {"fuel_capacity": 40}

# ----------------------------------------------------------------------------- experiments
N_SCENARIOS = 20                # random scenarios seeded from our CMS IDs (Part C)
DEPTH_NODE_BUDGET = 100_000     # expansions allowed to DLS / IDS before giving up
