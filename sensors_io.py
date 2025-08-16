# Extracted group: sensors_io
# From 'RUNMAXSPEED copy.PY'

def sub_data_handler(sub_info):
    global tof_distances
    tof_distances = sub_info

def sub_attitude_info_handler(attitude_info):
    global current_yaw, current_roll
    yaw, pitch, roll = attitude_info
    current_yaw = yaw
    current_roll = roll

def _read_tof_front():
    """อ่านค่า ToF ด้านหน้าปัจจุบัน (บางรุ่นรายงานแค่ช่องหน้า index 0)"""
    try:
        v = tof_distances[0]
        return 0 if v is None else int(v)
    except Exception:
        return 0

def _robust_reduce(samples):
    """ลดสัญญาณรบกวน: ตัด outlier ปลายบน/ล่าง แล้วคืน median ของส่วนกลาง"""
    if not samples:
        return 0
    xs = sorted([max(0,int(s)) for s in samples if s is not None])
    if not xs:
        return 0
    k = max(0, int(len(xs) * OUTLIER_REJECT_PCT))
    core = xs[k: len(xs)-k] if len(xs) - 2*k > 0 else xs
    mid = core[len(core)//2] if core else 0
    return mid

def measure_direction(ep_gimbal, rel_dir,
                      n=TOF_NUM_SAMPLES,
                      settle=TOF_SETTLE_SEC,
                      dwell=TOF_DWELL_SEC,
                      interval=TOF_SAMPLE_INTERVAL):
    """
    หมุนกิมบอลไปทิศ rel_dir -> หน่วงให้นิ่ง -> เก็บ n ตัวอย่างแบบเว้นระยะ
    คืนค่า median แบบตัด outlier
    """
    yaw = rel_dir_to_gimbal_yaw(rel_dir)
    ep_gimbal.moveto(pitch=-10, yaw=yaw,
                     pitch_speed=GIMBAL_PITCH_SPEED,
                     yaw_speed=GIMBAL_YAW_SPEED).wait_for_completed()
    time.sleep(settle)

    samples = []
    t0 = time.time()
    while time.time() - t0 < dwell:
        samples.append(_read_tof_front())
        time.sleep(interval)
        if len(samples) >= n:
            break

    d_est = _robust_reduce(samples)
    try:
        detect_and_record_marker(rel_dir=rel_dir, d_est_mm=d_est, yaw_cmd_deg=yaw)
    except Exception:
        pass
    return d_est

def quick_distance(ep_gimbal, rel_dir):
    """วัดระยะเร็วในทิศ rel_dir: หมุนกิมบอลพร้อม settle สั้น ๆ แล้วอ่าน ToF เดียว"""
    try:
        yaw = rel_dir_to_gimbal_yaw(rel_dir)
        ep_gimbal.moveto(pitch=0, yaw=yaw,
                         pitch_speed=GIMBAL_PITCH_SPEED,
                         yaw_speed=GIMBAL_YAW_SPEED).wait_for_completed()
        time.sleep(0.02)
    except Exception:
        pass
    v = _read_tof_front()
    return 0 if v is None else int(v)

def get_distance_for_relative_direction(ep_gimbal, rel_dir):
    """อ่านระยะทางในทิศ rel_dir แบบหลาย sample + ลด noise"""
    return measure_direction(ep_gimbal, rel_dir)

def on_detect_marker(marker_info):
    """Callback จาก vision สำหรับ marker detection: เก็บ snapshot ล่าสุด"""
    global markers_latest
    try:
        count = len(marker_info)
    except Exception:
        count = 0
    latest = []
    for i in range(0, count):
        try:
            x, y, w, h, info = marker_info[i]
            # ฝั่ง SDK ให้ x,y,w,h อยู่ในสัดส่วน 0..1 (เทียบกับเฟรม 640x360/720p)
            latest.append({
                "x": float(x), "y": float(y),
                "w": float(w), "h": float(h),
                "info": str(info)
            })
        except Exception:
            continue
    markers_latest = latest

def _update_marker_position(marker_id, xf, yf, bearing_deg=None):
    """อัปเดตตำแหน่ง marker ด้วย EMA เพื่อให้ตำแหน่งนิ่งขึ้น"""
    now = time.time()
    rec = markers_by_id.get(marker_id)
    if rec is None:
        markers_by_id[marker_id] = {"x": xf, "y": yf, "bearing": bearing_deg, "count": 1, "last": now}
    else:
        alpha = 0.4
        rec["x"] = (1 - alpha) * rec["x"] + alpha * xf
        rec["y"] = (1 - alpha) * rec["y"] + alpha * yf
        if bearing_deg is not None:
            rec["bearing"] = bearing_deg
        rec["count"] += 1
        rec["last"] = now
    # sync ลง markers_found โดย key เป็นพิกัดต่อเนื่อง (float)
    try:
        # ลบคีย์เดิมของ marker เดียวกัน (ถ้ามี) แล้วเพิ่มคีย์ใหม่ตามตำแหน่งล่าสุด
        for k in [k for k, v in list(markers_found.items()) if str(v) == str(marker_id)]:
            try:
                del markers_found[k]
            except Exception:
                pass
        markers_found[(round(markers_by_id[marker_id]["x"], 4), round(markers_by_id[marker_id]["y"], 4))] = marker_id
    except Exception:
        pass

def detect_and_record_marker(rel_dir=None, d_est_mm=None, yaw_cmd_deg=None):
    """โปรเจกต์ marker ล่าสุดลงพิกัดกริดแบบต่อเนื่อง
    - rel_dir: 0/90/180/270 ใช้คำนวณมุมโลกจากหัวรถ (ถ้าไม่ส่ง yaw_cmd_deg)
    - yaw_cmd_deg: มุมกิมบอลที่สั่ง (deg) อ้างอิงตัวรถ ใช้ได้แม้เป็น -90..+90
    - d_est_mm: ระยะโดยประมาณ (mm)
    """
    if d_est_mm is None or d_est_mm <= 0:
        return
    if not markers_latest:
        return
    if yaw_cmd_deg is not None:
        base_deg = clamp_heading(heading + float(yaw_cmd_deg))
    else:
        base_deg = clamp_heading(heading + float(rel_dir or 0))
    for mk in markers_latest:
        try:
            mx = float(mk.get("x", 0.5))
            my = float(mk.get("y", 0.5))
            mw = float(mk.get("w", 0.0))
            mh = float(mk.get("h", 0.0))
            marker_id = str(mk.get("info", "?"))

            # 1) ปรับความแม่นยำของระยะ: รวม ToF กับระยะจากขนาดกล่อง (ใกล้/ไกล)
            #    ใช้ประมาณระยะจากขนาดแนวตั้งของ marker (สมมุติ pinhole)
            #    d_from_size_mm = K / (fraction_of_frame)  โดย K เทียบจาก MARKER_SIZE_MM และ HFOV/VFOV โดยหยาบ
            #    เราจะผสมแบบ weighted โดยเชื่อ ToF มากขึ้นเมื่อดั้งเดิมไม่ใช่ 0
            d_tof = float(d_est_mm) if d_est_mm is not None else 0.0
            # คำนวณระยะจากความสูงในเฟรม (สัดส่วน 0..1) — ใส่ guard
            if mh > 0.0:
                # สมมุติ vertical FOV ~ CAMERA_HFOV_DEG * (CAMERA_RES_HEIGHT/CAMERA_RES_WIDTH)
                vfov = CAMERA_HFOV_DEG * (float(CAMERA_RES_HEIGHT) / float(CAMERA_RES_WIDTH))
                # ค่าคงที่ง่ายๆ สำหรับแปลงความสูงเฟรมเป็นระยะ: k ≈ size / tan(theta)
                # ใช้เส้นตรงกลับ: ระยะ ~ MARKER_SIZE_MM / (mh * c) โดย c เป็นสเกลคงที่ที่ต้องปรับจูน
                c = 1.4  # สเกลหยาบสำหรับเฟรม 720p (ต้องจูนหน้างาน)
                d_size = max(0.0, MARKER_SIZE_MM / max(1e-3, mh * c))
            else:
                d_size = 0.0

            if d_tof > 0 and d_size > 0:
                # ผสมแบบถ่วงน้ำหนัก (เชื่อ ToF มากกว่าเล็กน้อย)
                d_mm = 0.65 * d_tof + 0.35 * d_size
            elif d_tof > 0:
                d_mm = d_tof
            else:
                d_mm = d_size
            if d_mm <= 0:
                continue

            # 2) คำนวณ bearing จากตำแหน่งแนวนอนของ marker
            offset_deg = (mx - 0.5) * CAMERA_HFOV_DEG
            bearing_deg = clamp_heading(base_deg + offset_deg)
            rad = math.radians(90.0 - bearing_deg)  # 0°=N -> หมุนสู่แกนคณิต (0 rad = E)
            d_cells = float(d_mm) / float(CELL_SIZE)
            x0 = current_x + 0.5
            y0 = current_y + 0.5
            xf = x0 + math.cos(rad) * d_cells
            yf = y0 + math.sin(rad) * d_cells

            # 3) ถ้าต้องการปรับให้ snap เข้าใกล้ผนังจริง (ลด error ใกล้กำแพง)
            if SNAP_TO_KNOWN_WALLS:
                try:
                    # ถ้าใกล้ขอบแนวดิ่งพอดีและเซลล์นั้นเป็นผนังจริงให้ snap เข้าเส้น
                    # แนวคิด: ถ้าองศาใกล้ทิศ N/S มาก ให้พิจารณาแก้เฉพาะ y; ถ้าใกล้ E/W มาก ให้แก้เฉพาะ x
                    hd = bearing_deg % 360
                    if abs(((hd - 0 + 180) % 360) - 180) < 15 or abs(((hd - 180 + 180) % 360) - 180) < 15:
                        # ใกล้แกน North/South => ปรับแกน y ให้ใกล้ค่ากึ่งระหว่างเส้นกริด
                        pass
                    elif abs(((hd - 90 + 180) % 360) - 180) < 15 or abs(((hd - 270 + 180) % 360) - 180) < 15:
                        # ใกล้แกน East/West => ปรับแกน x
                        pass
                except Exception:
                    pass
            _update_marker_position(marker_id, xf, yf, bearing_deg=bearing_deg)
        except Exception:
            continue

