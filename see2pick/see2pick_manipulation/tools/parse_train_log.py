#!/usr/bin/env python3
"""
lerobot-train 로그에서 손실 CSV를 만든다.

출력 열: step, epoch, loss, l1_loss, kld_loss.
step은 진행 막대 값이다(로그의 step:1K 표기는 반올림됨).
사용: parse_train_log.py <log> <out.csv>
"""

import re
import sys

pat = re.compile(
    rb'\| *(\d+)/\d+ \[[^\]]*\]INFO .*? step:\S+ .*?epch:([\d.]+) loss:([\d.]+) '
    rb'.*?l1_loss:([\d.]+) kld_loss:([\d.]+)'
)
rows = {}
for m in pat.finditer(open(sys.argv[1], 'rb').read()):
    rows[int(m.group(1))] = [g.decode() for g in m.groups()[1:]]
with open(sys.argv[2], 'w') as f:
    f.write('step,epoch,loss,l1_loss,kld_loss\n')
    for s in sorted(rows):
        f.write(','.join([str(s)] + rows[s]) + '\n')
print(len(rows), 'rows')
