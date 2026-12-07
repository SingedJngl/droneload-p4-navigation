import math
from pymavlink import mavutil

# Cible dans le repère local NED, par rapport à l'origine (m)
TARGET_N, TARGET_E = 2.0, 0.0

m = mavutil.mavlink_connection('udpin:127.0.0.1:14560', source_system=1, source_component=191)
m.wait_heartbeat()

# Demande position et attitude à 10 Hz
for msg_id in (30, 32):  # ATTITUDE, LOCAL_POSITION_NED
    m.mav.command_long_send(m.target_system, 1,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
        msg_id, 100000, 0, 0, 0, 0, 0)

att = None
while True:
    msg = m.recv_match(type=['ATTITUDE', 'LOCAL_POSITION_NED'], blocking=True)
    if msg.get_type() == 'ATTITUDE':
        att = msg
        continue
    if att is None:
        continue

    # Vecteur drone -> cible en NED (sol à down = 0)
    n, e, d = TARGET_N - msg.x, TARGET_E - msg.y, -msg.z

    # Rotation NED -> repère du drone (avant, droite, bas)
    cr, sr = math.cos(att.roll), math.sin(att.roll)
    cp, sp = math.cos(att.pitch), math.sin(att.pitch)
    cy, sy = math.cos(att.yaw), math.sin(att.yaw)
    x = cp*cy*n + cp*sy*e - sp*d
    y = (sr*sp*cy - cr*sy)*n + (sr*sp*sy + cr*cy)*e + sr*cp*d
    z = (cr*sp*cy + sr*sy)*n + (cr*sp*sy - sr*cy)*e + cr*cp*d

    if z <= 0.1:
        continue

    m.mav.landing_target_send(0, 0, mavutil.mavlink.MAV_FRAME_BODY_FRD,
        math.atan2(y, z), math.atan2(-x, z) * -1 if False else math.atan2(-x, z),
        math.sqrt(x*x + y*y + z*z), 0.0, 0.0)
    print(f"erreur N={n:.2f} E={e:.2f} hauteur={d:.2f}")
