# Extracted group: positioning
# From 'RUNMAXSPEED copy.PY'

def _target_wall_mid_mm():
    # เลือกกลางช่วงของโหมดปกติเป็นค่าเป้าหมายฐาน
    try:
        return int((TARGET_WALL_MIN_MM + TARGET_WALL_MAX_MM) / 2)
    except Exception:
        return 260

def approach_wall_to_band(ep_chassis, ep_gimbal):
    """If current cell has any wall edges (-1) but ToF distance is > band max,
    nudge toward that wall until ToF is within [TARGET_WALL_MIN_MM, TARGET_WALL_MAX_MM].
    Checks all four sides; for each side with wall, set gimbal to that side and adjust.
    """
    pos = (current_x, current_y)
    edges = get_cell_edge_state(*pos)
    dirs = [(0,  'N'), (90, 'E'), (180, 'S'), (270, 'W')]

    # Helper: treat out-of-bounds edges as non-physical (skip approaching those)
    def is_edge_oob(rel_dir: int) -> bool:
        world_heading = clamp_heading(heading + rel_dir)
        nx, ny = get_next_position(current_x, current_y, world_heading)
        return not in_bounds(nx, ny)

    # Detect narrow cell (3 walls) — only count real (in-bounds) walls
    wall_flags = {
        0: (edges['N'] == -1 and not is_edge_oob(0)),
        90: (edges['E'] == -1 and not is_edge_oob(90)),
        180: (edges['S'] == -1 and not is_edge_oob(180)),
        270: (edges['W'] == -1 and not is_edge_oob(270)),
    }
    wall_count = sum(1 for v in wall_flags.values() if v)
    if wall_count >= 3:
        # Specialized narrow-cell logic: pick ONE side to approach to avoid conflicts
        band_min = NARROW_WALL_MIN_MM
        band_max = NARROW_WALL_MAX_MM

        # Find the sole open side
        open_sides = [rel for rel, is_wall in wall_flags.items() if not is_wall]
        open_rel = open_sides[0] if open_sides else None

        # Choose perpendicular wall candidates to open side
        if open_rel in (0, 180):
            cand_rels = [90, 270]
        elif open_rel in (90, 270):
            cand_rels = [0, 180]
        else:
            cand_rels = [rel for rel, is_wall in wall_flags.items() if is_wall]

        # Filter to actual walls
        cand_rels = [r for r in cand_rels if wall_flags.get(r, False)]

        # Measure distances and pick the farthest beyond band_max
        rel_to_adjust = None
        best_d = -1
        for rel in cand_rels:
            try:
                yaw_cmd = rel_dir_to_gimbal_yaw(rel)
                ep_gimbal.moveto(pitch=0, yaw=yaw_cmd,
                                 pitch_speed=GIMBAL_PITCH_SPEED,
                                 yaw_speed=GIMBAL_YAW_SPEED).wait_for_completed()
                time.sleep(0.02)
                try:
                    detect_and_record_marker(rel_dir=rel, d_est_mm=_read_tof_front(), yaw_cmd_deg=yaw_cmd)
                except Exception:
                    pass
            except Exception:
                pass
            d = _read_tof_front()
            if d == 0:
                d = get_distance_for_relative_direction(ep_gimbal, rel)
            if d > band_max and d > best_d:
                best_d = d
                rel_to_adjust = rel

        if rel_to_adjust is not None:
            # Approach only; do not back-off in narrow mode
            x_spd, y_spd = 0.0, 0.0
            if rel_to_adjust == 0:      x_spd = APPROACH_SPEED_MS
            elif rel_to_adjust == 180:  x_spd = -APPROACH_SPEED_MS
            elif rel_to_adjust == 90:   y_spd = APPROACH_SPEED_MS
            elif rel_to_adjust == 270:  y_spd = -APPROACH_SPEED_MS

            t0 = time.time()
            while True:
                v = _read_tof_front()
                if v == 0:
                    v = get_distance_for_relative_direction(ep_gimbal, rel_to_adjust)
                if v > 0 and v <= band_max:
                    break
                if v > 0 and v <= EMERGENCY_BRAKE_MM:
                    break
                ep_chassis.drive_speed(x=x_spd, y=y_spd, z=0)
                time.sleep(0.02)
                if time.time() - t0 > APPROACH_TIMEOUT_S:
                    break
            ep_chassis.drive_speed(x=0, y=0, z=0)

        # Restore gimbal forward and exit (do not adjust multiple sides in narrow cell)
        try:
            ep_gimbal.moveto(pitch=0, yaw=0,
                             pitch_speed=GIMBAL_PITCH_SPEED,
                             yaw_speed=GIMBAL_YAW_SPEED).wait_for_completed()
            time.sleep(GIMBAL_SETTLE_DELAY)
        except Exception:
            pass
        return
    elif wall_count == 2 and (
        (wall_flags[0] and wall_flags[180]) or (wall_flags[90] and wall_flags[270])
    ):
        # Corridor logic: choose the farther of the two opposite walls, approach only
        band_min = CORRIDOR_WALL_MIN_MM
        band_max = CORRIDOR_WALL_MAX_MM

        if wall_flags[0] and wall_flags[180]:
            pair = [0, 180]
        else:
            pair = [90, 270]

        rel_to_adjust = None
        best_d = -1
        for rel in pair:
            if not wall_flags.get(rel, False):
                continue
            try:
                yaw_cmd = rel_dir_to_gimbal_yaw(rel)
                ep_gimbal.moveto(pitch=0, yaw=yaw_cmd,
                                 pitch_speed=GIMBAL_PITCH_SPEED,
                                 yaw_speed=GIMBAL_YAW_SPEED).wait_for_completed()
                time.sleep(0.02)
                try:
                    detect_and_record_marker(rel_dir=rel, d_est_mm=_read_tof_front(), yaw_cmd_deg=yaw_cmd)
                except Exception:
                    pass
            except Exception:
                pass
            d = _read_tof_front()
            if d == 0:
                d = get_distance_for_relative_direction(ep_gimbal, rel)
            if d > band_max and d > best_d:
                best_d = d
                rel_to_adjust = rel

        if rel_to_adjust is not None:
            x_spd, y_spd = 0.0, 0.0
            if rel_to_adjust == 0:      x_spd = APPROACH_SPEED_MS
            elif rel_to_adjust == 180:  x_spd = -APPROACH_SPEED_MS
            elif rel_to_adjust == 90:   y_spd = APPROACH_SPEED_MS
            elif rel_to_adjust == 270:  y_spd = -APPROACH_SPEED_MS

            t0 = time.time()
            while True:
                v = _read_tof_front()
                if v == 0:
                    v = get_distance_for_relative_direction(ep_gimbal, rel_to_adjust)
                if v > 0 and v <= band_max:
                    break
                if v > 0 and v <= EMERGENCY_BRAKE_MM:
                    break
                ep_chassis.drive_speed(x=x_spd, y=y_spd, z=0)
                time.sleep(0.02)
                if time.time() - t0 > APPROACH_TIMEOUT_S:
                    break
            ep_chassis.drive_speed(x=0, y=0, z=0)

        try:
            ep_gimbal.moveto(pitch=0, yaw=0,
                             pitch_speed=GIMBAL_PITCH_SPEED,
                             yaw_speed=GIMBAL_YAW_SPEED).wait_for_completed()
            time.sleep(GIMBAL_SETTLE_DELAY)
        except Exception:
            pass
        return
    else:
        band_min = TARGET_WALL_MIN_MM
        band_max = TARGET_WALL_MAX_MM

    for rel, name in dirs:
        # Only consider sides that are walls in this cell matrix
        if rel == 0 and edges['N'] != -1: continue
        if rel == 90 and edges['E'] != -1: continue
        if rel == 180 and edges['S'] != -1: continue
        if rel == 270 and edges['W'] != -1: continue
        # Skip out-of-bounds (virtual) walls
        if is_edge_oob(rel):
            continue

        # Point gimbal to side
        try:
            yaw_cmd = rel_dir_to_gimbal_yaw(rel)
            ep_gimbal.moveto(pitch=0, yaw=yaw_cmd,
                             pitch_speed=GIMBAL_PITCH_SPEED,
                             yaw_speed=GIMBAL_YAW_SPEED).wait_for_completed()
            time.sleep(0.02)
            try:
                detect_and_record_marker(rel_dir=rel, d_est_mm=_read_tof_front(), yaw_cmd_deg=yaw_cmd)
            except Exception:
                pass
        except Exception:
            pass

        # Read ToF and decide whether to approach (treat OOB as non-physical)
        d = _read_tof_front()
        if d == 0:
            d = get_distance_for_relative_direction(ep_gimbal, rel)
        if d == 0:
            continue

        # If already within band, skip
        if band_min <= d <= band_max:
            continue

        # If too far (> band max), move toward the wall (in-bounds only)
        if d > band_max:
            # Select velocity in body frame based on rel side
            x_spd, y_spd = 0.0, 0.0
            if rel == 0:      x_spd = APPROACH_SPEED_MS
            elif rel == 180:  x_spd = -APPROACH_SPEED_MS
            elif rel == 90:   y_spd = APPROACH_SPEED_MS
            elif rel == 270:  y_spd = -APPROACH_SPEED_MS

            t0 = time.time()
            while True:
                v = _read_tof_front()
                if v == 0:
                    v = get_distance_for_relative_direction(ep_gimbal, rel)
                if v > 0 and v <= TARGET_WALL_MAX_MM:
                    break
                # Safety: emergency brake if unexpectedly too close
                if v > 0 and v <= EMERGENCY_BRAKE_MM:
                    break
                ep_chassis.drive_speed(x=x_spd, y=y_spd, z=0)
                time.sleep(0.02)
                if time.time() - t0 > APPROACH_TIMEOUT_S:
                    break
            ep_chassis.drive_speed(x=0, y=0, z=0)

        # If too close (< band min), back off a little (in-bounds only)
        elif d < band_min and not (wall_count >= 3 and NARROW_ONLY_APPROACH):
            x_spd, y_spd = 0.0, 0.0
            if rel == 0:      x_spd = -APPROACH_SPEED_MS
            elif rel == 180:  x_spd = APPROACH_SPEED_MS
            elif rel == 90:   y_spd = -APPROACH_SPEED_MS
            elif rel == 270:  y_spd = APPROACH_SPEED_MS

            t0 = time.time()
            while True:
                v = _read_tof_front()
                if v == 0:
                    v = get_distance_for_relative_direction(ep_gimbal, rel)
                if v >= TARGET_WALL_MIN_MM:
                    break
                ep_chassis.drive_speed(x=x_spd, y=y_spd, z=0)
                time.sleep(0.02)
                if time.time() - t0 > APPROACH_TIMEOUT_S:
                    break
            ep_chassis.drive_speed(x=0, y=0, z=0)

    # Restore gimbal forward
    try:
        ep_gimbal.moveto(pitch=0, yaw=0,
                         pitch_speed=GIMBAL_PITCH_SPEED,
                         yaw_speed=GIMBAL_YAW_SPEED).wait_for_completed()
        time.sleep(GIMBAL_SETTLE_DELAY)
    except Exception:
        pass

def _is_real_wall_rel(rel_dir: int) -> bool:
    """ตรวจว่าด้าน rel_dir ในเซลล์ปัจจุบันเป็นผนังจริง (และไม่ใช่ OOB)"""
    edges = get_cell_edge_state(current_x, current_y)
    if rel_dir == 0:  v = edges['N']
    elif rel_dir == 90: v = edges['E']
    elif rel_dir == 180: v = edges['S']
    else: v = edges['W']
    world_heading = clamp_heading(heading + rel_dir)
    nx, ny = get_next_position(current_x, current_y, world_heading)
    return (v == -1) and in_bounds(nx, ny)

def center_in_cell_pid(ep_chassis, ep_gimbal):
    """ขยับหุ่นเข้าสู่กึ่งกลางเซลล์แบบ PD โดยใช้ ToF กับผนังจริงรอบๆ"""
    t0 = time.time()
    last_ex = 0.0
    last_ey = 0.0
    target = float(_target_wall_mid_mm())

    def clamp(v, lo, hi):
        return hi if v > hi else lo if v < lo else v

    while True:
        # วัดระยะรอบตัว (เน้นเฉพาะทิศที่เป็นผนังจริง)
        dF = quick_distance(ep_gimbal, 0) if _is_real_wall_rel(0) else 0
        dB = quick_distance(ep_gimbal, 180) if _is_real_wall_rel(180) else 0
        dR = quick_distance(ep_gimbal, 90) if _is_real_wall_rel(90) else 0
        dL = quick_distance(ep_gimbal, 270) if _is_real_wall_rel(270) else 0

        # safety
        any_mm = [v for v in (dF, dB, dR, dL) if v > 0]
        if any_mm and min(any_mm) <= EMERGENCY_BRAKE_MM:
            break

        # สร้าง error แต่ละแกน (mm): สมดุลระยะถึงกลางเซลล์
        ex_mm = 0.0
        ey_mm = 0.0
        # แกน x ใช้ระยะหน้า/หลัง
        have_FB = (dF > 0) or (dB > 0)
        if have_FB:
            if dF > 0 and dB > 0:
                ex_mm = (target - dF) - (target - dB)
            elif dF > 0:
                ex_mm = (target - dF)
            elif dB > 0:
                ex_mm = -(target - dB)
        # แกน y ใช้ระยะขวา/ซ้าย
        have_RL = (dR > 0) or (dL > 0)
        if have_RL:
            if dR > 0 and dL > 0:
                ey_mm = (target - dR) - (target - dL)
            elif dR > 0:
                ey_mm = (target - dR)
            elif dL > 0:
                ey_mm = -(target - dL)

        # เงื่อนไขจบ: ถ้ามีอย่างน้อยหนึ่งแกนให้ควบคุม และ error ภายใน tolerance
        if ((not have_FB) or abs(ex_mm) <= CENTER_TOL_MM) and ((not have_RL) or abs(ey_mm) <= CENTER_TOL_MM):
            break

        # PD คำนวณความเร็วในหน่วย m/s (body frame)
        ex_m = ex_mm / 1000.0
        ey_m = ey_mm / 1000.0
        dex = (ex_m - last_ex) / max(1e-3, CENTER_DT)
        dey = (ey_m - last_ey) / max(1e-3, CENTER_DT)
        vx = CENTER_KP * ex_m + CENTER_KD * dex
        vy = CENTER_KP * ey_m + CENTER_KD * dey
        last_ex, last_ey = ex_m, ey_m

        # จำกัดและตั้งค่าความเร็วขั้นต่ำเพื่อเอาชนะแรงเสียดทาน
        def with_min(v):
            if abs(v) < 1e-6:
                return 0.0
            s = CENTER_MIN_SPEED
            return math.copysign(max(s, min(abs(v), CENTER_MAX_SPEED)), v)

        if have_FB:
            vx = with_min(vx)
        else:
            vx = 0.0
        if have_RL:
            vy = with_min(vy)
        else:
            vy = 0.0

        ep_chassis.drive_speed(x=vx, y=vy, z=0)
        time.sleep(CENTER_DT)

        if time.time() - t0 > CENTER_TIMEOUT_S:
            break

    ep_chassis.drive_speed(x=0, y=0, z=0)

