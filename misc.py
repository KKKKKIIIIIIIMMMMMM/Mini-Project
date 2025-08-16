# Extracted group: misc
# From 'RUNMAXSPEED copy.PY'

def decide_walkable(prev_edge_val, dist):
    """
    prev_edge_val: ค่าเดิมบนเมทริกซ์ขอบ (-1/0/1)
    dist: ระยะ ToF ที่วัดได้ (mm)
    ใช้ hysteresis: เปิดต้องมากกว่า threshold+OPEN, ปิดต้องน้อยกว่า threshold-CLOSE
    ถ้าเดิมไม่รู้ (0) ใช้ threshold ปกติ
    """
    if prev_edge_val == 1:
        return dist > (WALL_THRESHOLD + WALL_MARGIN_OPEN)
    elif prev_edge_val == -1:
        return dist > (WALL_THRESHOLD + WALL_MARGIN_CLOSE)
    else:
        return dist > WALL_THRESHOLD

