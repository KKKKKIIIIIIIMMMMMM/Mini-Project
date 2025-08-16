# Extracted group: movement
# From 'RUNMAXSPEED copy.PY'

def clamp_heading(deg):
    return (deg + 360) % 360

def rel_dir_to_gimbal_yaw(rel_dir: int) -> int:
    # map 270 -> -90, keep in [-180,180] (เลี่ยงสั่ง 270°)
    return ((int(rel_dir) % 360) + 180) % 360 - 180

def _angle_diff_deg(a, b):
    """smallest signed difference a-b in degrees in [-180,180]"""
    return (a - b + 180) % 360 - 180

def ang_diff_deg(a, b):
    """Alias for compatibility with PID code"""
    return _angle_diff_deg(a, b)

def is_tight_cell(cell):
    """True if current cell likely tight (>=2 real walls)"""
    edges = get_cell_edge_state(cell[0], cell[1])
    return sum(1 for v in edges.values() if v == -1) >= 2

def ang_norm180(a):
    while a > 180:
        a -= 360
    while a < -180:
        a += 360
    return a

def shortest_delta(target, current):
    return ang_norm180(target - current)

def calibrate_sign(ep_chassis):
    """
    ทดสอบว่าคำสั่ง move(z=+10) ทำให้ yaw เพิ่ม(+) หรือ ลด(-)
    คืนค่า sign = +1 หรือ -1 และหมุนกลับมายังมุมเดิม
    """
    print("[CAL] เริ่มคาลิเบรตทิศทาง z ...")
    y0 = current_yaw
    cmd = 10.0
    ep_chassis.move(x=0, y=0, z=cmd, z_speed=ROTATE_SPEED).wait_for_completed()
    time.sleep(WAIT_AFTER_ROTATE)
    y1 = current_yaw

    actual = shortest_delta(y1, y0)
    sign = 1 if actual > 0 else -1
    print(f"[CAL] yaw0={y0:.2f}° -> yaw1={y1:.2f}° | actual Δ={actual:.2f}° => sign={sign:+d}")

    back_cmd = -cmd
    ep_chassis.move(x=0, y=0, z=back_cmd, z_speed=ROTATE_SPEED).wait_for_completed()
    time.sleep(WAIT_AFTER_ROTATE)
    print("[CAL] คืนตำแหน่งเรียบร้อย")

    # Apply a small right-bias rotation (+2° to the right) each calibration
    try:
        desired_right_deg = -0.5
        # Right turn is negative yaw in standard math convention; convert to z command using calibrated sign
        z_step = (-desired_right_deg) / float(sign if sign != 0 else 1)
        ep_chassis.move(x=0, y=0, z=z_step, z_speed=ROTATE_SPEED).wait_for_completed()
        time.sleep(WAIT_AFTER_ROTATE)
        print(f"[CAL] Applied +{desired_right_deg:.1f}° right bias")
    except Exception:
        pass

    return sign

def align_chassis_heading(ep_chassis):
    """Environment-aware yaw alignment.
    - Skip in tight spaces (>=2 walls) or when near wall.
    - Align only in open cells (<=1 wall) and with low z speed.
    - Stop early if within tolerance or timeout.
    """
    if init_yaw_deg is None:
        return
    # Skip if current cell is tight (>=2 walls)
    edges = get_cell_edge_state(current_x, current_y)
    wall_count = sum(1 for v in edges.values() if v == -1)
    if wall_count >= 2:
        return
    # Skip if too close to any wall by raw ToF
    try:
        if 0 < _read_tof_front() < NEAR_WALL_ALIGN_SKIP_MM:
            return
    except Exception:
        pass

    err = _angle_diff_deg(init_yaw_deg, yaw_deg)
    if abs(err) <= ALIGN_TOLERANCE_DEG:
        return
    # Use precise rotate with calibrated sign, short pulses
    target = init_yaw_deg
    rotate_to_yaw(ep_chassis, target_yaw=target, speed=min(ALIGN_Z_SPEED, 40), timeout=1.2, tol=ALIGN_TOLERANCE_DEG)

def rotate_to_yaw(ep_chassis, target_yaw: float, speed: float = None, timeout: float = 1.2, tol: float = None):
    """Stub for simplified demo: skip alignment rotation."""
    return

def move_with_emergency(ep_chassis, ep_gimbal, rel_dir, distance_m=0.6, speed=MOVE_SPEED):
    """Move in rel_dir using ep_chassis.move with gimbal leading and emergency brake.
    rel_dir: 0=forward, 90=right, 180=back, 270=left
    Return True if completed full distance; False if braked.
    """
    global current_x, current_y, heading, trajectory

    # Point gimbal first
    try:
        yaw_cmd = rel_dir_to_gimbal_yaw(rel_dir)
        ep_gimbal.moveto(pitch=0, yaw=yaw_cmd,
                         pitch_speed=GIMBAL_PITCH_SPEED,
                         yaw_speed=GIMBAL_YAW_SPEED).wait_for_completed()
        time.sleep(0.02)
        try:
            detect_and_record_marker(rel_dir=rel_dir, d_est_mm=_read_tof_front(), yaw_cmd_deg=yaw_cmd)
        except Exception:
            pass
    except Exception:
        pass

    # Emergency brake check before moving
    v_mm = _read_tof_front()
    if v_mm > 0 and v_mm <= EMERGENCY_BRAKE_MM:
        print(f"🧱 Emergency brake before move at ~{v_mm} mm; movement aborted")
        return False

    # Simple ep_chassis.move based on direction
    d = int(rel_dir) % 360
    start_cell = (current_x, current_y)
    aborted = False
    
    try:
        if d == 0:  # forward
            ep_chassis.move(x=distance_m, y=0, z=0, xy_speed=speed).wait_for_completed()
        elif d == 180:  # back
            ep_chassis.move(x=-distance_m, y=0, z=0, xy_speed=speed).wait_for_completed()
        elif d == 90:  # right
            ep_chassis.move(x=0, y=distance_m, z=0, xy_speed=speed).wait_for_completed()
        elif d == 270:  # left
            ep_chassis.move(x=0, y=-distance_m, z=0, xy_speed=speed).wait_for_completed()
    except Exception as e:
        print(f"⚠️ Move failed: {e}")
        return False

    # stop
    ep_chassis.drive_speed(x=0, y=0, z=0)

    if aborted:
        print(f"🧱 Emergency brake at ~{_read_tof_front()} mm; movement aborted")
        return False

    # Completed move (not aborted): snap to grid cell update
    if not aborted:
        # Prefer odom-based step to avoid desync; fallback to logical step
        try:
            if d == 0:   new_pos = (start_cell[0], start_cell[1] + 1)
            elif d == 180:new_pos = (start_cell[0], start_cell[1] - 1)
            elif d == 90: new_pos = (start_cell[0] + 1, start_cell[1])
            else:         new_pos = (start_cell[0] - 1, start_cell[1])
            current_x_tmp, current_y_tmp = new_pos
            # Assign globals safely
            globals()['current_x'], globals()['current_y'] = current_x_tmp, current_y_tmp
            update_extents(current_x_tmp, current_y_tmp)
        except Exception:
            update_position(heading + rel_dir)
        trajectory.append((current_x, current_y))
        time.sleep(SLEEP_AFTER_MOVE)
        # Align yaw to initial heading (keep axis constant)
        try:
            align_chassis_heading(ep_chassis)
        except Exception:
            pass
        # Precise centering at cell center using PD with ToF
        try:
            center_in_cell_pid(ep_chassis, ep_gimbal)
        except Exception as _e:
            print(f"⚠️ center_in_cell_pid error: {_e}")
        return True
    return False

def move_with_emergency_pid(ep_chassis, ep_gimbal, rel_dir, distance_m=0.60,
                            kp=KP_MOVE_CELL, ki=KI_MOVE_CELL, kd=KD_MOVE_CELL,
                            vmax=10, settle_tol=0.01, timeout=6.0):
    """
    ย้าย 1 เซลล์ด้วย PID โดยอิงระยะจริงจาก sub_position + ตรวจเบรกฉุกเฉินด้วย ToF
    rel_dir: 0=หน้า, 90=ขวา, 180=ถอย, 270=ซ้าย
    คืนค่า True ถ้าครบระยะ, False ถ้าถูกเบรก/timeout
    """
    import time

    # ---- หมุน gimbal ไปทิศที่จะวิ่ง + detect marker รอบสั้น ๆ (ถ้ามี) ----
    try:
        yaw_cmd = rel_dir_to_gimbal_yaw(rel_dir)
        ep_gimbal.moveto(pitch=0, yaw=yaw_cmd,
                         pitch_speed=GIMBAL_PITCH_SPEED,
                         yaw_speed=GIMBAL_YAW_SPEED).wait_for_completed()
        time.sleep(0.02)
        try:
            detect_and_record_marker(rel_dir=rel_dir, d_est_mm=_read_tof_front(), yaw_cmd_deg=yaw_cmd)
        except Exception:
            pass
    except Exception:
        pass

    # ---- Emergency brake ก่อนเริ่มขยับ ----
    v_mm = _read_tof_front()
    if v_mm > 0 and v_mm <= EMERGENCY_BRAKE_MM:
        print(f"🧱 Emergency brake before PID-move at ~{v_mm} mm; movement aborted")
        return False

    # ---- สมัครรับตำแหน่งแบบชั่วคราว ----
    cur_x_m, cur_y_m = 0.0, 0.0
    def _pos_cb(info):
        nonlocal cur_x_m, cur_y_m
        try:
            x, y, _ = info
            cur_x_m, cur_y_m = float(x), float(y)
        except Exception:
            pass

    ep_chassis.sub_position(freq=50, callback=_pos_cb)
    time.sleep(0.08)  # ให้ได้ค่าเริ่มต้น

    # เลือกแกนวิ่งจาก rel_dir
    d = int(rel_dir) % 360
    axis = "x" if d in (0, 180) else "y"
    direction = +1 if d in (0, 90) else -1

    # เก็บจุดเริ่ม
    x0, y0 = cur_x_m, cur_y_m

    # ---- PID ----
    e_prev = 0.0
    i_term = 0.0
    t_prev = time.time()

    def pid_step(error):
        nonlocal e_prev, i_term, t_prev
        t = time.time()
        dt = max(1e-3, t - t_prev)
        i_term += ki * error * dt
        # anti-windup
        i_term_clamped = max(min(i_term, vmax), -vmax)
        d_term = kd * (error - e_prev) / dt
        u = kp * error + i_term_clamped + d_term
        # ลิมิตความเร็ว
        u = max(min(u, vmax), -vmax)
        e_prev, t_prev = error, t
        return u

    # ใช้ yaw-hold ให้หน้าหุ่นตรงทิศวิ่ง
    try:
        yaw_target = float(current_yaw)
        yaw_target = ang_norm180(yaw_target + (0 if d == 0 else (90 if d == 90 else (180 if d == 180 else -90))))
    except Exception:
        yaw_target = 0.0

    t0 = time.time()
    dt_print = 0.0
    aborted = False

    try:
        while True:
            # ระยะที่เดินจริงตามแกน
            dx = cur_x_m - x0
            dy = cur_y_m - y0
            progress = dx if axis == "x" else dy
            progress_signed = direction * progress
            remaining = distance_m - progress_signed

            # เงื่อนไขถึงเป้า
            if remaining <= settle_tol:
                break

            # Emergency brake ระหว่างวิ่ง
            v_mm = _read_tof_front()
            if v_mm > 0 and v_mm <= EMERGENCY_BRAKE_MM:
                print(f"🧱 Emergency brake during PID-move at ~{v_mm} mm; stop now")
                aborted = True
                break

            # คำนวณคำสั่งความเร็วจาก PID
            u = pid_step(remaining)

            # taper ใกล้เป้า ลด overshoot
            if remaining < 0.20:
                limit = 0.25 + 2.0 * remaining
                u = max(min(u, limit), -limit)

            # Yaw-hold (สัดส่วนอย่างเดียว)
            try:
                yaw_err = ang_diff_deg(current_yaw, yaw_target)
                if abs(yaw_err) <= YAW_HOLD_DEADZONE:
                    z_cmd = 0.0
                else:
                    z_gain = YAW_HOLD_KP * (YAW_HOLD_TIGHT_FACTOR if is_tight_cell((current_x, current_y)) else 1.0)
                    z_cmd = max(min(z_gain * yaw_err, YAW_HOLD_MAX_Z), -YAW_HOLD_MAX_Z)
            except Exception:
                z_cmd = 0.0

            # map เป็นคำสั่ง x/y
            vx = u * direction if axis == "x" else 0.0
            vy = u * direction if axis == "y" else 0.0

            ep_chassis.drive_speed(x=vx, y=vy, z=z_cmd)

            # พิมพ์ดีบักเป็นพัก ๆ
            now = time.time()
            if now - dt_print > 0.2:
                try:
                    ye = locals().get('yaw_err', 0)
                except Exception:
                    ye = 0
                print(f"[PID move] dir={rel_dir} prog={progress_signed:.3f}m  remain={remaining:.3f}m  cmd={u:.3f} m/s  yaw_err≈{ye:.1f}")
                dt_print = now

            # timeout กันค้าง
            if now - t0 > timeout:
                print("Timeout: PID move aborted to protect.")
                aborted = True
                break

            time.sleep(0.02)

    finally:
        # หยุดและยกเลิก sub
        try:
            ep_chassis.drive_speed(x=0, y=0, z=0)
        except Exception:
            pass
        try:
            ep_chassis.unsub_position()
        except Exception:
            pass
        time.sleep(0.04)

    # อัปเดตพิกัดเซลล์ถ้าสำเร็จ
    if not aborted:
        start_cell = (current_x, current_y)
        try:
            if d == 0:   new_pos = (start_cell[0], start_cell[1] + 1)
            elif d == 180:new_pos = (start_cell[0], start_cell[1] - 1)
            elif d == 90: new_pos = (start_cell[0] + 1, start_cell[1])
            else:         new_pos = (start_cell[0] - 1, start_cell[1])
            globals()['current_x'], globals()['current_y'] = new_pos
            update_extents(*new_pos)
            trajectory.append(new_pos)
            print(f"✅ PID-move {rel_dir}° done -> now at {new_pos}")
            return True
        except Exception as e:
            print(f"⚠️ Cell update failed after PID-move: {e}")
            return True
    return False

def move_forward(ep_chassis, ep_gimbal):
    global current_x, current_y, heading, trajectory
    
    move_with_emergency(ep_chassis, ep_gimbal, rel_dir=0, distance_m=0.6, speed=MOVE_SPEED)
    if 'CALIBRATE_AFTER_EACH_MOVE' in globals() and CALIBRATE_AFTER_EACH_MOVE:
        calibrate_sign(ep_chassis)

def move_back(ep_chassis, ep_gimbal):

    global current_x, current_y, heading, trajectory
    move_with_emergency(ep_chassis, ep_gimbal, rel_dir=180, distance_m=0.6, speed=MOVE_SPEED)
    if 'CALIBRATE_AFTER_EACH_MOVE' in globals() and CALIBRATE_AFTER_EACH_MOVE:
        calibrate_sign(ep_chassis)

def move_side(ep_chassis, ep_gimbal, left=True):
    global current_x, current_y, heading, trajectory
    rel = 270 if left else 90
    move_with_emergency(ep_chassis, ep_gimbal, rel_dir=rel, distance_m=0.6, speed=MOVE_SPEED)
    print(f"Moved {'LEFT' if left else 'RIGHT'} -> now at ({current_x},{current_y})")
    if 'CALIBRATE_AFTER_EACH_MOVE' in globals() and CALIBRATE_AFTER_EACH_MOVE:
        calibrate_sign(ep_chassis)

