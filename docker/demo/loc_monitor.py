#!/usr/bin/env python3
"""Records the graph-localizer output (/gnc/ekf, ff_msgs/EkfState) and simulator ground truth
(/loc/truth/pose) and, on SIGINT/shutdown, prints localization error statistics."""
import bisect, math, signal, sys
import rospy
from ff_msgs.msg import EkfState
from geometry_msgs.msg import PoseStamped

truth = []   # (t, x, y, z, qx, qy, qz, qw)
est = []
conf = {0: 0, 1: 0, 2: 0}

def cb_truth(m):
    p, q = m.pose.position, m.pose.orientation
    truth.append((m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))

def cb_ekf(m):
    p, q = m.pose.position, m.pose.orientation
    est.append((m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w, m.ml_count, m.of_count))
    conf[m.confidence] = conf.get(m.confidence, 0) + 1

def report():
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/loc_stats.txt'
    ts = [t[0] for t in truth]
    errs, aerrs, mls = [], [], []
    for e in est:
        i = bisect.bisect_left(ts, e[0])
        cands = [j for j in (i - 1, i) if 0 <= j < len(ts)]
        if not cands:
            continue
        j = min(cands, key=lambda k: abs(ts[k] - e[0]))
        if abs(ts[j] - e[0]) > 0.05:
            continue
        g = truth[j]
        errs.append(math.sqrt(sum((e[k] - g[k]) ** 2 for k in (1, 2, 3))))
        d = abs(sum(e[k] * g[k] for k in (4, 5, 6, 7)))
        aerrs.append(math.degrees(2 * math.acos(min(1.0, d))))
        mls.append(e[8])
    with open(out, 'w') as f:
        f.write('n_truth %d\nn_est %d\nn_matched %d\n' % (len(truth), len(est), len(errs)))
        f.write('confidence_good %d\nconfidence_poor %d\nconfidence_lost %d\n' % (conf.get(0, 0), conf.get(1, 0), conf.get(2, 0)))
        if errs:
            rmse = math.sqrt(sum(x * x for x in errs) / len(errs))
            f.write('pos_rmse_m %.4f\npos_mean_m %.4f\npos_max_m %.4f\n' % (rmse, sum(errs) / len(errs), max(errs)))
            f.write('rot_mean_deg %.3f\nrot_max_deg %.3f\n' % (sum(aerrs) / len(aerrs), max(aerrs)))
            f.write('ml_features_mean %.1f\n' % (sum(mls) / len(mls)))
            f.write('duration_s %.1f\n' % (est[-1][0] - est[0][0]))

rospy.init_node('osrr_loc_monitor', disable_signals=True)
rospy.Subscriber('/loc/truth/pose', PoseStamped, cb_truth, queue_size=1000)
rospy.Subscriber('/gnc/ekf', EkfState, cb_ekf, queue_size=1000)
stop = [False]
signal.signal(signal.SIGINT, lambda *a: stop.__setitem__(0, True))
signal.signal(signal.SIGTERM, lambda *a: stop.__setitem__(0, True))
while not stop[0]:
    rospy.sleep(0.2) if not rospy.is_shutdown() else stop.__setitem__(0, True)
report()
