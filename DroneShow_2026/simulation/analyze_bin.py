from pymavlink import mavutil
import sys

mlog = mavutil.mavlink_connection("/home/ymori/ntm_drone_sim/logs/logs/00000102.BIN")

att_msgs = []
mode_msgs = []
while True:
    m = mlog.recv_msg()
    if m is None: break
    mtype = m.get_type()
    if mtype == 'ATT':
        att_msgs.append(m)
    elif mtype == 'MODE':
        mode_msgs.append((m.TimeUS, m.Mode, m.ModeNum))

loiter_start = [t for t, mode, num in mode_msgs if num == 5][0]
loiter_end = [t for t, mode, num in mode_msgs if num == 9][0]

l_att = [m for m in att_msgs if loiter_start <= m.TimeUS <= loiter_end]
print(f"Loiter duration: {(loiter_end - loiter_start)/1e6:.2f}s, samples: {len(l_att)}")

for sec in range(0, int((loiter_end - loiter_start)/1e6) + 1):
    t_target = loiter_start + sec * 1e6
    closest = min(l_att, key=lambda m: abs(m.TimeUS - t_target))
    print(f"  t={sec:2d}s: Roll={closest.Roll:5.2f} deg, DesRoll={closest.DesRoll:5.2f} deg, Pitch={closest.Pitch:5.2f} deg, DesPitch={closest.DesPitch:5.2f} deg")

sys.exit(0)




guided_end = [t for t, mode, num in mode_msgs if num != 4 and t > guided_start][0]

g_att = [m for m in att_msgs if guided_start <= m.TimeUS <= guided_end]
print(f"\nGuided phase duration: {(guided_end - guided_start)/1e6:.2f}s")
print(f"Guided Max Roll: {max(abs(m.Roll) for m in g_att):.2f} deg, Max Pitch: {max(abs(m.Pitch) for m in g_att):.2f} deg")

trans_att = [m for m in att_msgs if (11.8 * 1e6) <= m.TimeUS <= (12.3 * 1e6)]
print("\nAttitude around t=12.03s in 107:")
for m in trans_att:
    print(f"  t={m.TimeUS/1e6:.3f}s: Roll={m.Roll:.2f} deg, DesRoll={m.DesRoll:.2f} deg, Pitch={m.Pitch:.2f} deg, DesPitch={m.DesPitch:.2f} deg")

sys.exit(0)


if l_xkf:
    x0, y0 = l_xkf[0].PN, l_xkf[0].PE
    drifts = [((m.PN - x0)**2 + (m.PE - y0)**2)**0.5 for m in l_xkf]
step = max(1, len(l_xkf) // 10)
print("\nLOITER trajectory every ~1.5s in BIN 102:")
for i in range(0, len(l_xkf), step):
    m = l_xkf[i]
    d = ((m.PN - x0)**2 + (m.PE - y0)**2)**0.5
    print(f"  t={(m.TimeUS - loiter_start)/1e6:4.1f}s: PN={m.PN:5.2f}, PE={m.PE:5.2f}, drift={d:4.2f}m, alt={-m.PD:4.2f}m, VN={m.VN:5.2f}, VE={m.VE:5.2f}")
sys.exit(0)







print("Errors:")
for e in err_msgs:
    print(f"  t={e.TimeUS/1e6:.2f}s: Subsys={e.Subsys}, ECode={e.ECode}")

print("Status messages:")
for t, msg in stat_msgs:
    print(f"  t={t/1e6:.2f}s: {msg}")

print("\nModes recorded in BIN:")
for t, mode, num in mode_msgs:
    print(f"  t={t/1e6:.2f}s: Mode={mode} ({num})")
sys.exit(0)



while True:
    m = mlog.recv_msg()
    if m is None:
        break
    mtype = m.get_type()
    if mtype == 'MODE':
        mode_msgs.append((m.TimeUS, m.Mode, m.ModeNum))
    elif mtype == 'CTUN':
        ctun_msgs.append(m)
    elif mtype == 'RCIN':
        rcin_msgs.append(m)
    elif mtype == 'PSCZ':
        pscz_msgs.append(m)

print("Modes recorded in BIN:")
for t, mode, num in mode_msgs:
    print(f"  t={t/1e6:.2f}s: Mode={mode} ({num})")

print(f"Total CTUN msgs: {len(ctun_msgs)}")
# Filter CTUN around LOITER mode
if len(mode_msgs) >= 3:
    loiter_start_t = None
    loiter_end_t = None
    for t, mode, num in mode_msgs:
        if num == 5:
            loiter_start_t = t
        elif loiter_start_t and loiter_end_t is None:
            loiter_end_t = t
    
    print(f"Loiter start t: {loiter_start_t/1e6:.2f}s, end t: {loiter_end_t/1e6 if loiter_end_t else 0:.2f}s")
    
    loiter_rcin = [m for m in rcin_msgs if loiter_start_t <= m.TimeUS <= (loiter_end_t or 1e12)]
    print(f"RCIN msgs during Loiter: {len(loiter_rcin)}")
    if loiter_rcin:
        step_rc = max(1, len(loiter_rcin) // 10)
        for i in range(0, len(loiter_rcin), step_rc):
            m = loiter_rcin[i]
            d = m.to_dict()
            print(f"  t={(m.TimeUS - loiter_start_t)/1e6:.2f}s | C1={d.get('C1')} | C2={d.get('C2')} | C3={d.get('C3')} | C4={d.get('C4')}")
    
    loiter_ctun = [m for m in ctun_msgs if loiter_start_t <= m.TimeUS <= (loiter_end_t or 1e12)]
    print(f"CTUN msgs during Loiter: {len(loiter_ctun)}")
    if loiter_ctun:
        print("Fields in CTUN:", loiter_ctun[0].get_fieldnames())
        step = max(1, len(loiter_ctun) // 10)
        for i in range(0, len(loiter_ctun), step):
            m = loiter_ctun[i]
            d = m.to_dict()
            print(f"  t={(m.TimeUS - loiter_start_t)/1e6:.2f}s | ThI={d.get('ThI')} | ThO={d.get('ThO'):.3f} | ThH={d.get('ThH', 0):.3f} | DAlt={d.get('DAlt'):.2f} | Alt={d.get('Alt'):.2f} | BAlt={d.get('BAlt',0):.2f} | CRt={d.get('CRt',0):.2f} | DCRt={d.get('DCRt',0):.2f}")

    if pscz_msgs:
        loiter_pscz = [m for m in pscz_msgs if loiter_start_t <= m.TimeUS <= (loiter_end_t or 1e12)]
        print(f"PSCZ msgs during Loiter: {len(loiter_pscz)}")
        if loiter_pscz:
            print("Fields in PSCZ:", loiter_pscz[0].get_fieldnames())
            step = max(1, len(loiter_pscz) // 5)
            for i in range(0, len(loiter_pscz), step):
                m = loiter_pscz[i]
                d = m.to_dict()
                print(f"  t={(m.TimeUS - loiter_start_t)/1e6:.2f}s | TPosZ={d.get('TPosZ'):.2f} | PosZ={d.get('PosZ'):.2f} | TVelZ={d.get('TVelZ'):.2f} | VelZ={d.get('VelZ'):.2f} | TAccZ={d.get('TAccZ',0):.2f} | AccZ={d.get('AccZ',0):.2f}")
