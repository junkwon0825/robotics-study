#!/usr/bin/env python3
"""
진단용 재생 서버(5일차 블록 A): policy_server.py와 같은 프로토콜로, 정책 대신 학습 데이터의 action을 돌려준다.

policy_trials.py(10 Hz, 팔 점 1개 0.1 s + GripperCommand)라는 "실행 경로"가 시연 action을 그대로 받았을 때
큐브를 집을 수 있는지 본다. 집으면 실행 경로는 문제가 아니고, 못 집으면 실행 경로가 원인 후보다.
관측(이미지·state)은 받기만 하고 쓰지 않는다(open-loop 재생).

reset 요청의 name 'seed<seed>_<color>'로 npz 디렉터리에서 seed·색이 같은 성공 episode 하나를 고르고
act 요청 k번째에 action[k]를 돌려준다(episode가 끝나면 마지막 action 유지).

사용: python3 replay_server.py --npz-dir <dir1> [<dir2> ...] [--port 5555]
"""

import argparse
import glob
import json
from multiprocessing.connection import Listener
import os

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--npz-dir', nargs='+', required=True, help='앞 디렉터리부터 찾는다')
    ap.add_argument('--port', type=int, default=5555)
    a = ap.parse_args()
    idx = {}
    for fn in [f for d in a.npz_dir for f in sorted(glob.glob(os.path.join(d, '*.npz')))]:
        m = json.loads(str(np.load(fn)['meta']))
        if str(m['success']) == '1':
            idx.setdefault(f"seed{m['seed']}_{m['color']}", fn)
    print(f'재생 episode {len(idx)}개: {a.npz_dir}', flush=True)
    with Listener(('127.0.0.1', a.port), authkey=b'see2pick') as lis:
        while True:
            conn = lis.accept()
            acts, k = None, 0
            try:
                while True:
                    req = conn.recv()
                    if req.get('cmd') == 'reset':
                        fn = idx.get(req.get('name'))
                        acts = np.load(fn)['action'] if fn else None
                        k = 0
                        shown = os.path.basename(fn) if fn else '없음'
                        print(f"reset {req.get('name')} → {shown}", flush=True)
                        conn.send({'ok': True})
                        continue
                    if acts is None:
                        act = list(req['state'])   # 해당 episode 없음: 제자리
                    else:
                        act = acts[min(k, len(acts) - 1)].astype(float).tolist()
                    k += 1
                    conn.send({'action': act, 'infer_ms': 0.0})
            except (EOFError, ConnectionResetError):
                print('연결 끊김', flush=True)


if __name__ == '__main__':
    main()
