#!/usr/bin/env python3
"""
큐브 화소 합성 이동 시험(실험 E, lerobot venv): 이미지 속 큐브만 알려진 거리만큼 옮기면 예측 닫는 위치가 따라가는가.

5-2의 바꿔치기(다른 episode의 큐브 화소를 붙임)는 고정 위 카메라에서만 뜻이 있다. 손목 카메라는 팔과 함께
움직이므로, 같은 장면에서 큐브를 책상 위로 Δ(world xy)만큼 옮겼을 때 보일 화소 이동을 카메라 모델로 계산해
큐브 화소를 그만큼 옮긴다(나머지 화소·state·다른 카메라 이미지는 그대로).
  - 카메라 자세: 위 카메라는 scene.CAMERA_DEFAULTS. 손목 카메라는 그 프레임 state의 정기구학(URDF 사슬)
    + omx_wrist_camera.urdf.xacro의 장착 자세. 투영은 핀홀(fx = W / (2 tan(hfov/2)), 정사각 화소).
  - 큐브 화소: 채도 마스크(image_swap_sensitivity.cube_mask). 지운 자리는 마스크 밖 화소의 중앙값으로 채운다.
  - Δ는 (±15 mm, 0), (0, ±15 mm). 기울기 = Σ(예측 이동 · Δ) / Σ|Δ|². 1이면 따라감, 0이면 반응 없음.
  - 큐브가 화면 밖이거나 마스크 화소가 30개 미만이면 그 프레임·카메라는 건너뛰고 개수를 센다.
큐브 위치는 scene.sample_layout(seed)의 처음 배치다(분석용, 정책 입력 아님).
사용: ~/venvs/lerobot/bin/python cube_shift_sensitivity.py --ckpt <pretrained_model> --root <v5>
      --repo-id see2pick/omx_pick_sim_v5 --episodes-json eps.json --anchor close --out out.json
"""

import argparse
import importlib.util
import json
import math
import os

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
TOP, WRIST = 'observation.images.top', 'observation.images.wrist'
# omx_wrist_camera.urdf.xacro 기본값과 같아야 한다
WRIST_MOUNT = {'x': 0.07, 'z': 0.05, 'pitch': 0.56, 'width': 320, 'height': 240, 'hfov': 1.396}
DELTAS = [(0.015, 0.0), (-0.015, 0.0), (0.0, 0.015), (0.0, -0.015)]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


ik = _load('ik', os.path.join(HERE, '..', 'see2pick_manipulation', 'ik.py'))
scene = _load(
    'scene', os.path.join(HERE, '..', '..', 'see2pick_bringup', 'see2pick_bringup', 'scene.py')
)
swap = _load('swap', os.path.join(HERE, 'image_swap_sensitivity.py'))


def rot_y(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1.0]])


def rot_z(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def trans(x, y, z):
    m = np.eye(4)
    m[:3, 3] = (x, y, z)
    return m


def link5_pose(q):
    """URDF 사슬(open_manipulator_x_arm.urdf.xacro): world → link5."""
    j1, j2, j3, j4 = q[:4]
    return (
        trans(0.012, 0, 0)
        @ rot_z(j1)
        @ trans(0, 0, 0.0595)
        @ rot_y(j2)
        @ trans(0.024, 0, 0.128)
        @ rot_y(j3)
        @ trans(0.124, 0, 0)
        @ rot_y(j4)
    )


def wrist_pose(q):
    return (
        link5_pose(q) @ trans(WRIST_MOUNT['x'], 0, WRIST_MOUNT['z']) @ rot_y(WRIST_MOUNT['pitch'])
    )


def top_pose():
    c = scene.CAMERA_DEFAULTS
    return trans(c['cam_x'], c['cam_y'], c['cam_z']) @ rot_z(c['cam_yaw']) @ rot_y(c['cam_pitch'])


def project(T, w, h, hfov, p):
    """Gazebo 카메라 링크(+x 시선, +y 왼쪽, +z 위) 핀홀 투영. 뒤쪽이면 None."""
    pc = np.linalg.inv(T) @ np.array([p[0], p[1], p[2], 1.0])
    if pc[0] <= 1e-3:
        return None
    f = w / (2 * math.tan(hfov / 2))
    return np.array([w / 2 - f * pc[1] / pc[0], h / 2 - f * pc[2] / pc[0]])


def shift_cube(img, dxy, exclude=None):
    """
    큐브 화소를 (du, dv) 화소만큼 옮긴 이미지와 마스크 화소 수(img [3,H,W], 0..1).

    exclude: 큐브가 아닌 채도 높은 고정 화소(손목 화면의 로봇 빨간 표시). 마스크에서 뺀다.
    지운 자리는 마스크 밖 화소의 중앙값으로 채운다.
    """
    m = swap.cube_mask(img, grow=3)
    if exclude is not None:
        m = m & ~exclude
    er = img.clone()
    er[:, m] = img[:, ~m].median(dim=1).values[:, None]
    du, dv = int(round(dxy[0])), int(round(dxy[1]))
    vs, us = torch.nonzero(m, as_tuple=True)
    v2, u2 = vs + dv, us + du
    ok = (v2 >= 0) & (v2 < img.shape[1]) & (u2 >= 0) & (u2 < img.shape[2])
    out = er.clone()
    out[:, v2[ok], u2[ok]] = img[:, vs[ok], us[ok]]
    return out, int(m.sum())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--root', required=True)
    ap.add_argument('--repo-id', required=True)
    ap.add_argument('--episodes-json', required=True)
    ap.add_argument('--anchor', choices=['close', 'start'], default='close')
    ap.add_argument('--offsets', type=int, nargs='+', default=None)
    ap.add_argument('--out', required=True)
    ap.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    ap.add_argument('--crop-top', default='',
                    help='실험 F: 이동한 뒤 위 이미지에 crop "top,left,h,w"(image_crop.py, 추론과 같음)')
    ap.add_argument('--resize-top', default='', help='실험 F: crop 뒤 resize "H,W"')
    a = ap.parse_args()
    _ic = _load('image_crop', os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                           'image_crop.py'))
    crop, resize = _ic.parse(a.crop_top), _ic.parse(a.resize_top)

    def top_tf(x):
        if not (crop or resize):
            return x
        u8 = (x.permute(1, 2, 0).numpy() * 255.0).round().clip(0, 255).astype(np.uint8)
        return torch.from_numpy(_ic.crop_resize(u8, crop, resize)).permute(2, 0, 1).float() / 255.0

    offsets = a.offsets or ([-15, -10, -5, 0] if a.anchor == 'close' else [0, 5, 10, 15])
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors

    eps = json.load(open(a.episodes_json))
    cfg = PreTrainedConfig.from_pretrained(a.ckpt)
    cfg.device = a.device
    policy = get_policy_class(cfg.type).from_pretrained(a.ckpt, config=cfg)
    policy.to(a.device).eval()
    pre, post = make_pre_post_processors(cfg, pretrained_path=a.ckpt)
    cams = [k for k in (TOP, WRIST) if k in cfg.input_features]
    metas = {
        m['episode_index']: m
        for m in (
            json.loads(x) for x in open(os.path.join(a.root, 'meta', 'see2pick_episodes.jsonl'))
        )
    }
    ds = LeRobotDataset(a.repo_id, root=a.root, episodes=eps)
    hf = ds.hf_dataset.with_format('numpy')
    epi = np.asarray(hf['episode_index'])
    act_all = np.asarray(hf['action'])

    def predict(it, override=None):
        obs = {k: it[k] for k in cams}
        obs.update(override or {})
        if TOP in obs:
            obs[TOP] = top_tf(obs[TOP])
        obs['observation.state'] = it['observation.state']
        obs['task'] = 'pick the cube'
        with torch.inference_mode():
            ch = post(policy.predict_action_chunk(pre(obs)))
        return swap.close_target(ch.squeeze(0).cpu().float().numpy())[0]

    # 손목 화면의 고정 채도 화소(로봇 빨간 표시): episode 첫 프레임들에서 95% 이상 채도가 높은 화소
    static = None
    if WRIST in cams:
        firsts = [
            swap.cube_mask(ds[int(np.nonzero(epi == e)[0][0])][WRIST], grow=1).float() for e in eps
        ]
        static = torch.stack(firsts).mean(0) >= 0.95
        static = (
            torch.nn.functional.max_pool2d(static[None, None].float(), 5, stride=1, padding=2)[
                0, 0
            ]
            > 0
        )
    c = scene.CAMERA_DEFAULTS
    rows, skipped = [], {k: 0 for k in cams}
    for e in eps:
        idx = np.nonzero(epi == e)[0]
        kc = int(np.nonzero(act_all[idx, 4] < 0.0)[0][0])
        m = metas[e]
        cube = np.array(scene.sample_layout(m['seed'])[f"{m['color']}_cube"][:3])
        for o in offsets:
            k = min(max((kc if a.anchor == 'close' else 0) + o, 0), len(idx) - 1)
            it = ds[int(idx[k])]
            q = it['observation.state'].numpy()
            pa = predict(it)
            row = {
                'episode': int(e),
                'seed': m['seed'],
                'offset': o,
                'cube': cube.tolist(),
                'pred_orig': pa.round(4).tolist(),
                'err_orig_xy_mm': float(np.hypot(*(pa[:2] - cube[:2])) * 1e3),
                'shifts': {},
            }
            for cam in cams:
                if cam == TOP:
                    T, w, h, fov = (
                        top_pose(),
                        int(c['cam_width']),
                        int(c['cam_height']),
                        c['cam_hfov'],
                    )
                else:
                    T, w, h, fov = (
                        wrist_pose(q),
                        WRIST_MOUNT['width'],
                        WRIST_MOUNT['height'],
                        WRIST_MOUNT['hfov'],
                    )
                p0 = project(T, w, h, fov, cube)
                if p0 is None or not (0 <= p0[0] < w and 0 <= p0[1] < h):
                    skipped[cam] += 1
                    continue
                res = []
                for d in DELTAS:
                    p1 = project(T, w, h, fov, cube + np.array([d[0], d[1], 0.0]))
                    img2, npx = shift_cube(it[cam], p1 - p0, static if cam == WRIST else None)
                    if npx < 30:
                        break
                    pb = predict(it, {cam: img2})
                    res.append(
                        {
                            'delta_xy': list(d),
                            'px_shift': (p1 - p0).round(1).tolist(),
                            'dpred_xy': (pb[:2] - pa[:2]).round(5).tolist(),
                        }
                    )
                if len(res) < len(DELTAS):
                    skipped[cam] += 1
                    continue
                row['shifts'][cam] = res
            rows.append(row)
            print(
                f"ep {e} off {o}: err {row['err_orig_xy_mm']:.1f} mm "
                + ' '.join(f"{k.split('.')[-1]} {len(v)}" for k, v in row['shifts'].items()),
                flush=True,
            )

    def slope(rr, cam):
        d = np.array([s['delta_xy'] for r in rr for s in r['shifts'].get(cam, [])])
        p = np.array([s['dpred_xy'] for r in rr for s in r['shifts'].get(cam, [])])
        return (float((p * d).sum() / (d * d).sum()) if len(d) else None), len(d)

    out = {
        'ckpt': a.ckpt,
        'anchor': a.anchor,
        'cams': cams,
        'episodes': eps,
        'wrist_static_px': int(static.sum()) if static is not None else None,
        'n_frames': len(rows),
        'skipped_frames': skipped,
        'median_err_orig_xy_mm': float(np.median([r['err_orig_xy_mm'] for r in rows])),
        'slope': {},
        'per_offset': {},
        'rows': rows,
    }
    for cam in cams:
        s, n = slope(rows, cam)
        out['slope'][cam] = {'pooled': s, 'n_shifts': n}
        out['per_offset'][cam] = {
            str(o): slope([r for r in rows if r['offset'] == o], cam)[0] for o in offsets
        }
    json.dump(out, open(a.out, 'w'), indent=1)
    print(json.dumps({k: v for k, v in out.items() if k not in ('rows', 'episodes')}, indent=1))


if __name__ == '__main__':
    main()
