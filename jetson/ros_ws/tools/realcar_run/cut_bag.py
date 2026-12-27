"""cut_bag.py <元の bag> <出力> <開始 s> <長さ s>: 融合の再生に要るトピックだけ切り出す (元は読むだけ)"""
import sys,rosbag2_py as r
src,dst,o,L=sys.argv[1],sys.argv[2],float(sys.argv[3]),float(sys.argv[4])
T="/scan /imu/yaw_rate /imu/mag /imu/data_raw /imu/is_still /odom /odom/reset /surface_state/fast /run /actuator_cmd /active_controller /sensors/wheel_distance /imu/accel_peak".split()
rd=r.SequentialReader(); rd.open(r.StorageOptions(uri=src,storage_id='sqlite3'),r.ConverterOptions('cdr','cdr')); t0=rd.get_metadata().starting_time.nanoseconds
rd.set_filter(r.StorageFilter(topics=T)); w=r.SequentialWriter(); w.open(r.StorageOptions(uri=dst,storage_id='sqlite3'),r.ConverterOptions('cdr','cdr'))
for t in rd.get_all_topics_and_types():
    if t.name in T: w.create_topic(t)
rd.seek(int(t0+o*1e9)); n=0
while rd.has_next():
    a,d,t=rd.read_next()
    if t>t0+(o+L)*1e9: break
    w.write(a,d,t); n+=1
print(dst,n)
