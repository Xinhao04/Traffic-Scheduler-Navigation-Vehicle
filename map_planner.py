# ECE 5725 | Road distances and relative turns

# Map north is the top of the printed map.
POSITIONS = {node: divmod(index, 3) for index, node in enumerate("ABCDEFGHI")}
MARKERS = dict(zip("ABCDEFGHI", (2, 5, 20, 7, 6, 23, 4, 9, 26)))
HEADINGS = "NESW"
DIRECTIONS = {(-1, 0): "N", (0, 1): "E", (1, 0): "S", (0, -1): "W"}
TURNS = ("straight", "right 90", "turn around 180", "left 90")
ROADS = ("AB", "BC", "DE", "EF", "GH", "HI",
         "AD", "BE", "CF", "DG", "EH", "FI")
TURN_COUNT = {"straight": 0, "right 90": 1, "turn around 180": 2, "left 90": -1}


def road_graph(lengths):
    neighbors = {node: [] for node in POSITIONS}
    for (a, b), length in lengths.items():
        neighbors[a].append((b, length))
        neighbors[b].append((a, length))
    return neighbors


def route_steps(path, heading, lengths):
    for start, goal in zip(path, path[1:]):
        row, col = POSITIONS[start]
        next_row, next_col = POSITIONS[goal]
        direction = DIRECTIONS[next_row - row, next_col - col]
        # NESW runs clockwise. Three right turns give the same heading as one left.
        quarter_turns = (HEADINGS.index(direction) - HEADINGS.index(heading)) % 4
        road = "".join(sorted(start + goal))  # AB and BA use the same distance.
        yield start, goal, TURNS[quarter_turns], lengths[road], MARKERS[goal]
        heading = direction
