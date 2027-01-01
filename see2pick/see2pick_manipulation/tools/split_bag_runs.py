#!/usr/bin/env python3
"""
bag 하나에 여러 시뮬레이션 실행이 섞였을 때 첫 실행만 새 bag으로 떼어 낸다.

3~4일차 블록 1에서 녹화 프로세스가 run마다 멈추지 않아(비대화형 bash의 백그라운드 작업은
SIGINT를 무시한다) 한 bag에 뒤 run들이 계속 기록되었다. run마다 Gazebo를 새로 띄우므로
sim 시간이 0부터 다시 시작하고, 수신 시각(sim) 순서로 읽으면 run들이 서로 섞인다.
그래서 파일(도착) 순서로 읽고 /clock이 뒤로 1 s 넘게 돌아가는 첫 지점에서 자른다.

사용: split_bag_runs.py <in_bag_dir> <out_bag_dir> --tag yolo_r1
  출력은 mcap(zstd_fast), 메시지 시각은 그대로(sim)다. 첫 구간의 /pick/trial label이
  모두 --tag와 같은지 확인하고, 다르면 실패한다.
"""
import argparse
import json
import sys

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('in_bag')
    ap.add_argument('out_bag')
    ap.add_argument('--tag', required=True)
    ap.add_argument('--jump_s', type=float, default=1.0)
    a = ap.parse_args()

    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=a.in_bag, storage_id='mcap'),
            rosbag2_py.ConverterOptions('cdr', 'cdr'))
    rd.set_read_order(rosbag2_py.ReadOrder(rosbag2_py.ReadOrderSortBy.File))
    topics = rd.get_all_topics_and_types()

    wr = rosbag2_py.SequentialWriter()
    wr.open(rosbag2_py.StorageOptions(uri=a.out_bag, storage_id='mcap',
                                      storage_preset_profile='zstd_fast'),
            rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for i, t in enumerate(topics):
        wr.create_topic(rosbag2_py.TopicMetadata(
            id=i, name=t.name, type=t.type, serialization_format='cdr'))

    last_clock = None
    n_in = n_out = 0
    labels = {}
    cut = None
    while rd.has_next():
        topic, data, ts = rd.read_next()
        n_in += 1
        if topic == '/clock':
            c = deserialize_message(data, Clock).clock
            t = c.sec + c.nanosec * 1e-9
            if last_clock is not None and t < last_clock - a.jump_s:
                cut = {'at_msg': n_in, 'clock_before': last_clock, 'clock_after': t}
                break
            last_clock = t
        if topic == '/pick/trial':
            lab = json.loads(deserialize_message(data, String).data).get('label')
            labels[lab] = labels.get(lab, 0) + 1
        wr.write(topic, data, ts)
        n_out += 1
    del wr
    out = {'in': a.in_bag, 'out': a.out_bag, 'messages_in_read': n_in,
           'messages_out': n_out, 'cut': cut, 'trial_labels': labels,
           'last_clock_s': last_clock}
    print(json.dumps(out, ensure_ascii=False))
    if set(labels) != {a.tag}:
        print(f'첫 구간 label이 {a.tag}만이 아니다: {labels}', file=sys.stderr)
        sys.exit(1)


if __name__ == '__main__':
    main()
