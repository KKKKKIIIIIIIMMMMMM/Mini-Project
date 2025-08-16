# Extracted group: mapping
# From 'RUNMAXSPEED copy.PY'

def in_bounds(x, y):
    return 0 <= x < MAP_WIDTH and 0 <= y < MAP_HEIGHT

def update_extents(x, y):
    global min_x, max_x, min_y, max_y
    if x < min_x: min_x = x
    if x > max_x: max_x = x
    if y < min_y: min_y = y
    if y > max_y: max_y = y

def ensure_cell_matrix(cell):
    if cell not in cell_details:
        cell_details[cell] = [[0,0,0],[0,0,0],[0,0,0]]
    return cell_details[cell]

def set_cell_center_state(cell, value):
    m = ensure_cell_matrix(cell)
    if value == 2:   # marker
        m[1][1] = 2
    else:
        if m[1][1] != 2:
            m[1][1] = 1

def print_cell_matrix(cell):
    m = ensure_cell_matrix(cell)
    print(f"🧩 3x3 @ {cell}")
    for r in range(3):
        print(" ".join(f"{m[r][c]:2d}" for c in range(3)))

def update_cell_matrix_edge(cell, rel_dir, can_walk, out_of_bounds=False):
    """
    อัปเดต matrix 3×3:
      - set edge by rel_dir (0=N,90=E,180=S,270=W) => 1 (walk) / -1 (wall/out)
      - ถ้าเป็นกำแพง (-1) เติม -1 ทับตำแหน่งที่ยังเป็น 0 ทั้งแถว/คอลัมน์ตามกฎ 4 ขอบ
    """
    m = ensure_cell_matrix(cell)
    d = int(rel_dir) % 360
    if d not in (0,90,180,270):
        raise ValueError(f"Unexpected rel_dir: {rel_dir}")
    r, c = DIR_TO_MAT_IDX[d]
    val = -1 if (out_of_bounds or not can_walk) else 1
    m[r][c] = val

    if val == -1:
        if d == 0:      # front -> row 0
            for cc in range(3):
                if m[0][cc] == 0: m[0][cc] = -1
        elif d == 180:  # back  -> row 2
            for cc in range(3):
                if m[2][cc] == 0: m[2][cc] = -1
        elif d == 270:  # left  -> col 0
            for rr in range(3):
                if m[rr][0] == 0: m[rr][0] = -1
        elif d == 90:   # right -> col 2
            for rr in range(3):
                if m[rr][2] == 0: m[rr][2] = -1

def get_cell_edge_state(x, y):
    m = cell_details.get((x,y))
    if not m:
        return {'N':0,'E':0,'S':0,'W':0}
    return {
        'N': m[MAT_TOP[0]][MAT_TOP[1]],
        'E': m[MAT_RIGHT[0]][MAT_RIGHT[1]],
        'S': m[MAT_BOTTOM[0]][MAT_BOTTOM[1]],
        'W': m[MAT_LEFT[0]][MAT_LEFT[1]],
    }

def record_marker(cell, marker_id):
    markers_found[cell] = marker_id
    set_cell_center_state(cell, 2)

def get_next_position(x, y, direction):
    d = clamp_heading(direction)
    if d == 0:    return x, y + 1
    if d == 90:   return x + 1, y
    if d == 180:  return x, y - 1
    if d == 270:  return x - 1, y
    return x, y

def get_neighbors(x, y):
    return [(x, y+1), (x+1, y), (x, y-1), (x-1, y)]

def update_position(direction):
    global current_x, current_y
    nx, ny = get_next_position(current_x, current_y, direction)
    current_x, current_y = nx, ny
    update_extents(nx, ny)

def add_wall_between(a, b):
    if manhattan(a, b) != 1: return
    walls.add(frozenset((a, b)))

def is_wall_between(a, b):
    return frozenset((a, b)) in walls

def is_trusted_area(pos):
    return pos in trusted_map and trusted_map[pos].get('scanned', False)

def save_trusted_data(pos, walkable_neighbors):
    if pos not in trusted_map:
        trusted_map[pos] = {'neighbors': set(), 'scanned': False}
    trusted_map[pos]['neighbors'] = set(walkable_neighbors)
    trusted_map[pos]['scanned'] = True
    set_cell_center_state(pos, 1)
    print(f"💾 trusted @ {pos} -> {sorted(walkable_neighbors)}")

def get_trusted_neighbors(pos):
    return trusted_map.get(pos, {}).get('neighbors', set())

def build_walls_from_matrices():
    """
    อ่าน cell_details ทุกเซลล์ -> สร้างกำแพงแบบ shared-edge เฉพาะค่า -1
    ขอบบนของ (x,y): (x,y+1)-(x+1,y+1)
    ขอบขวาของ (x,y): (x+1,y)-(x+1,y+1)
    ขอบล่างของ (x,y): (x,y)-(x+1,y)
    ขอบซ้ายของ (x,y): (x,y)-(x,y+1)
    """
    new_walls = set()
    for (x,y), _m in cell_details.items():
        edges = get_cell_edge_state(x,y)
        if edges['N'] == -1:
            new_walls.add(frozenset(((x, y+1), (x+1, y+1))))
        if edges['E'] == -1:
            new_walls.add(frozenset(((x+1, y), (x+1, y+1))))
        if edges['S'] == -1:
            new_walls.add(frozenset(((x, y), (x+1, y))))
        if edges['W'] == -1:
            new_walls.add(frozenset(((x, y), (x, y+1))))
    return new_walls

def merge_wall_edges(wall_edges):
    segs = []
    for e in wall_edges:
        (x1,y1),(x2,y2) = tuple(e)
        if (x2,y2) < (x1,y1):
            x1,y1,x2,y2 = x2,y2,x1,y1
        segs.append((x1,y1,x2,y2))

    vertical  = defaultdict(list)    # key=x,  values=list of (y1,y2)
    horizontal= defaultdict(list)    # key=y,  values=list of (x1,x2)

    for x1,y1,x2,y2 in segs:
        if x1 == x2:
            x = x1; a,b = sorted([y1,y2])
            vertical[x].append((a,b))
        elif y1 == y2:
            y = y1; a,b = sorted([x1,x2])
            horizontal[y].append((a,b))

    merged = []
    for x, intervals in vertical.items():
        intervals.sort()
        cur_a, cur_b = intervals[0]
        for a,b in intervals[1:]:
            if a <= cur_b:
                cur_b = max(cur_b, b)
            else:
                merged.append(((x,cur_a),(x,cur_b)))
                cur_a,cur_b = a,b
        merged.append(((x,cur_a),(x,cur_b)))

    for y, intervals in horizontal.items():
        intervals.sort()
        cur_a, cur_b = intervals[0]
        for a,b in intervals[1:]:
            if a <= cur_b:
                cur_b = max(cur_b, b)
            else:
                merged.append(((cur_a,y),(cur_b,y)))
                cur_a,cur_b = a,b
        merged.append(((cur_a,y),(cur_b,y)))
    return merged

