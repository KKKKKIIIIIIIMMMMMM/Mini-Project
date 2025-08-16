# Extracted group: export_plot
# From 'RUNMAXSPEED copy.PY'

def current_width_height():
    return (max_x - min_x + 1), (max_y - min_y + 1)

def export_csv():
    with open("visited.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(["x","y"])
        for x,y in sorted(visited): w.writerow([x,y])
    with open("free.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(["x","y"])
        for x,y in sorted(known_free): w.writerow([x,y])
    with open("obstacles.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(["x","y"])
        for x,y in sorted(obstacle_map): w.writerow([x,y])
    with open("walls.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(["x1","y1","x2","y2"])
        for edge in sorted(walls, key=lambda e: tuple(sorted(list(e)))):
            (x1,y1),(x2,y2) = sorted(list(edge))
            w.writerow([x1,y1,x2,y2])
    with open("markers.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(["x","y","marker"])
        for (x,y), m in sorted(markers_found.items()):
            w.writerow([x,y,m])
    with open("cell_matrices.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(["cell_x","cell_y","r","c","value"])
        for (x,y), mat in sorted(cell_details.items()):
            for r in range(3):
                for c in range(3):
                    w.writerow([x, y, r, c, mat[r][c]])
    print("💾 saved: visited.csv, free.csv, obstacles.csv, walls.csv, markers.csv, cell_matrices.csv")

def export_csv_normalized():
    ox, oy = -min_x, -min_y
    def T(p): return (p[0]+ox, p[1]+oy)
    with open("visited_norm.csv","w",newline="") as f:
        w = csv.writer(f); w.writerow(["x","y"])
        for p in sorted(visited): w.writerow(T(p))
    with open("obstacles_norm.csv","w",newline="") as f:
        w = csv.writer(f); w.writerow(["x","y"])
        for p in sorted(obstacle_map): w.writerow(T(p))
    with open("walls_norm.csv","w",newline="") as f:
        w = csv.writer(f); w.writerow(["x1","y1","x2","y2"])
        for e in sorted(walls, key=lambda e: tuple(sorted(list(e)))):
            (a,b) = list(e)
            x1,y1 = T(a); x2,y2 = T(b)
            w.writerow([x1,y1,x2,y2])
    with open("markers_norm.csv","w",newline="") as f:
        w = csv.writer(f); w.writerow(["x","y","marker"])
        for (x,y), m in sorted(markers_found.items()):
            x2,y2 = T((x,y))
            w.writerow([x2,y2,m])
    print("💾 saved normalized CSVs: visited_norm.csv, obstacles_norm.csv, walls_norm.csv, markers_norm.csv")

def plot_map_from_matrices_ve_style(save_path=None):
    if not HAS_MPL:
        print("matplotlib not available; skip plotting.")
        return

    BG         = "#000000"
    GRID       = "#303030"
    WALL_COL   = "#f0f0f0"
    PATH_COL   = "#7bdff2"
    START_COL  = "#2cdc58"
    CURR_COL   = "#ff0000"

    # 1) สร้างกำแพงจาก matrix แล้ว merge (ยังอยู่บนเส้นกริดจำนวนเต็มเหมือนเดิม)
    walls_from_mat = build_walls_from_matrices()
    merged = merge_wall_edges(walls_from_mat)

    # 2) Bounding box (คิดจากพิกัดเซลล์ และตำแหน่ง marker ต่อเนื่อง)
    all_pts = list(visited) + [(0,0), (current_x, current_y)]
    try:
        if markers_found:
            all_pts += [tuple(p) for p in markers_found.keys()]
    except Exception:
        pass
    if not all_pts: all_pts = [(0,0)]
    xs = [p[0] for p in all_pts]; ys = [p[1] for p in all_pts]
    xmin, xmax = min(xs), max(xs); ymin, ymax = min(ys), max(ys)
    pad = 1.0; xmin -= pad; xmax += pad; ymin -= pad; ymax += pad

    fig, ax = plt.subplots(figsize=(10,10), facecolor=BG)
    ax.set_facecolor(BG)

    # 3) กริด (บนพิกัดจำนวนเต็ม)
    gx = range(int(xmin), int(xmax)+1)
    gy = range(int(ymin), int(ymax)+1)
    for x in gx: ax.plot([x,x], [ymin,ymax], linewidth=0.8, alpha=0.45, color=GRID)
    for y in gy: ax.plot([xmin,xmax], [y,y], linewidth=0.8, alpha=0.45, color=GRID)

    # 4) วาดเส้นทางแบบ "กึ่งกลางเซลล์"  ==> offset +0.5 ทั้งแกน
    if len(trajectory) >= 2:
        tx = [p[0] + 0.5 for p in trajectory]
        ty = [p[1] + 0.5 for p in trajectory]
        ax.plot(tx, ty, linewidth=6.0, alpha=0.25, color=PATH_COL)
        ax.plot(tx, ty, linewidth=2.4, alpha=1.0, linestyle=(0,(2,4)), color=PATH_COL)

    # 5) วาดกำแพง (ยังอยู่บนเส้นกริด)
    if merged:
        segs = [ [a,b] for (a,b) in merged ]
        lc_glow = LineCollection(segs, linewidths=8.0, alpha=0.35, color=WALL_COL)
        ax.add_collection(lc_glow)
        lc = LineCollection(segs, linewidths=4.0, alpha=1.0, color=WALL_COL)
        ax.add_collection(lc)

    # 5.5) Overlay exits (outside edges detected)
    if 'exits' in globals() and len(exits) > 0:
        exit_lines = []
        for (x, y, side) in exits:
            if side == "N":
                exit_lines.append([(x, y+1), (x+1, y+1)])
            elif side == "S":
                exit_lines.append([(x, y), (x+1, y)])
            elif side == "E":
                exit_lines.append([(x+1, y), (x+1, y+1)])
            elif side == "W":
                exit_lines.append([(x, y), (x, y+1)])
        lc_exit = LineCollection(exit_lines, linewidths=3.0, linestyles="dashed", colors="gold", zorder=6)
        ax.add_collection(lc_exit)
        for (x, y, side) in exits:
            if side == "N":
                mid = (x+0.5, y+1.0); text = (mid[0], mid[1] + 0.25)
            elif side == "S":
                mid = (x+0.5, y+0.0); text = (mid[0], mid[1] - 0.25)
            elif side == "E":
                mid = (x+1.0, y+0.5); text = (mid[0] + 0.25, mid[1])
            else:  # W
                mid = (x+0.0, y+0.5); text = (mid[0] - 0.25, mid[1])
            ax.annotate("EXIT", xy=mid, xytext=text,
                        arrowprops=dict(arrowstyle="->", lw=1.5, color="gold"),
                        fontsize=9, color="gold", ha="center", va="center", zorder=7)

    # 5.7) วาด marker ต่อเนื่อง (อาจอยู่ระหว่างกริด) + ทิศของ marker + ขนาดวงกลมตามความใกล้/ไกล
    if markers_by_id:
        for mid, rec in markers_by_id.items():
            x = rec.get("x"); y = rec.get("y"); b = rec.get("bearing")
            if x is None or y is None:
                continue
            # ให้ขนาดจุดสัมพันธ์กับความใกล้/ไกลโดยประมาณจาก cell distance
            try:
                # ระยะ cell จากตำแหน่งหุ่น
                d_cells = math.hypot(x - (current_x + 0.5), y - (current_y + 0.5))
                size = 90 if d_cells <= 1.2 else 70 if d_cells <= 2.5 else 60
            except Exception:
                size = 80
            ax.scatter([x], [y], s=size, marker="o", facecolors="#ffd166", edgecolors="#ff9900", linewidths=1.5, zorder=8)
            ax.annotate(str(mid), xy=(x, y), xytext=(x+0.02, y+0.02), fontsize=9, color="#ffeb99", zorder=9)
            if b is not None:
                rad = math.radians(90.0 - b)
                dx = 0.25 * math.cos(rad)
                dy = 0.25 * math.sin(rad)
                ax.arrow(x, y, dx, dy, width=0.01, head_width=0.1, head_length=0.12, color="#ffaa00", alpha=0.85, length_includes_head=True, zorder=8)

    # 6) จุดเริ่มและตำแหน่งปัจจุบันแสดงที่ "กลางเซลล์"
    ax.scatter([START_CELL[0]+0.5],[START_CELL[1]+0.5], s=160, facecolors="none", edgecolors=START_COL, linewidths=2.0, zorder=5)
    ax.scatter([current_x+0.5],[current_y+0.5], s=120, marker="x", color=CURR_COL, linewidths=2.2, zorder=6)

    ax.set_xlim(xmin, xmax+1)
    ax.set_ylim(ymin, ymax+1)
    ax.set_aspect('equal', adjustable='box')
    ax.set_xticks([]); ax.set_yticks([])
    ax.set_title("Map from cell matrices", color="#ddd", pad=14)
    plt.tight_layout()
    if save_path:
        plt.savefig(save_path, dpi=220, facecolor=fig.get_facecolor(), bbox_inches="tight")
        print(f"💾 saved figure to {save_path}")
    plt.show()

