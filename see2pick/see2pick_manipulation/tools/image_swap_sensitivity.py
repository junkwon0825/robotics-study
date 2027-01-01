#!/usr/bin/env python3
"""
정책의 시각 의존성 시험(lerobot venv, Gazebo 없음, 오프라인).

held-out episode의 "그리퍼 닫기 직전" 구간 프레임에서 state는 그대로 두고 이미지만 바꿔
정책이 예측한 "닫는 위치"(행동 묶음에서 그리퍼 명령이 처음 0 아래가 되는 관절 목표의 FK,
없으면 묶음 마지막 목표의 FK)를 비교한다.
  (a) 원래 이미지
  (b) 다른 배치(seed) episode의 같은 단계 이미지
  (c) 큐브 화소를 지운 이미지(색 마스크를 넓혀 배경 중앙값으로 채움)
  (d) 같은 단계 이미지들의 평균
  (e) 큐브만 바꿈: (c)에 다른 배치 episode 이미지의 큐브 화소만 붙인다(팔 모습은 원래 것)
  (f) 좌표만 바꿈(observation.environment_state가 있는 정책): 이미지는 원래 것, 검출 좌표만
      다른 배치 episode의 같은 단계 값으로 바꾼다. 다른 조건에서는 좌표를 원래 값으로 고정한다.
단계 기준: 데이터셋 action의 그리퍼 값이 처음 0 아래가 되는 프레임 k_c, 구간 k_c + offset.
큐브 위치는 scene.sample_layout(seed)의 처음 배치(=시뮬레이터에 놓인 위치)다. 사후 분석용이며
정책 입력에는 쓰지 않는다.
사용: ~/venvs/lerobot/bin/python image_swap_sensitivity.py --ckpt <pretrained_model>
      --root <ds> --repo-id <id> --episodes-json eps.json --out out.json [--save-examples dir]
"""

import argparse
import importlib.util
import json
import os

import numpy as np
import torch

_here = os.path.dirname(os.path.abspath(__file__))
ENV = 'observation.environment_state'
COLORS = ['red', 'green', 'blue']


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


ik = _load('ik', os.path.join(_here, '..', 'see2pick_manipulation', 'ik.py'))
scene = _load(
    'scene', os.path.join(_here, '..', '..', 'see2pick_bringup', 'see2pick_bringup', 'scene.py')
)


def cube_mask(img, grow=9):
    """채도가 높은 화소(큐브)를 grow 화소 창으로 넓힌 마스크."""
    mx, _ = img.max(0)
    mn, _ = img.min(0)
    sat = (mx - mn) / (mx + 1e-6)
    m = ((sat > 0.45) & (mx > 0.15))[None, None].float()
    return torch.nn.functional.max_pool2d(m, grow, stride=1, padding=grow // 2)[0, 0] > 0


def erase_cubes(img):
    """img: [3,H,W] float 0-1. 큐브 화소를 넓혀 배경 중앙값으로 채운다."""
    x = img.clone()
    m = cube_mask(x)
    bg = x[:, ~m].median(dim=1).values
    x[:, m] = bg[:, None]
    return x, int(m.sum())


def close_target(chunk):
    """chunk: [N,5] 관절 목표(실제 단위). 닫는 위치의 FK xyz와 묶음 안 닫기 여부."""
    idx = np.nonzero(chunk[:, 4] < 0.0)[0]
    k = int(idx[0]) if len(idx) else len(chunk) - 1
    return np.array(ik.fk(chunk[k, :4])[:3]), bool(len(idx))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--root', required=True)
    ap.add_argument('--repo-id', required=True)
    ap.add_argument('--episodes-json', required=True)
    ap.add_argument('--offsets', type=int, nargs='+', default=[-15, -10, -5, 0])
    ap.add_argument(
        '--anchor',
        choices=['close', 'start'],
        default='close',
        help='close: k_c + offset(닫기 직전 구간). start: episode 첫 프레임 + offset(팔이 홈 자세, 방향 결정 구간)',
    )
    ap.add_argument('--out', required=True)
    ap.add_argument('--save-examples', default='')
    ap.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    a = ap.parse_args()
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors

    eps = json.load(open(a.episodes_json))
    cfg = PreTrainedConfig.from_pretrained(a.ckpt)
    cfg.device = a.device
    policy = get_policy_class(cfg.type).from_pretrained(a.ckpt, config=cfg)
    policy.to(a.device).eval()
    pre, post = make_pre_post_processors(cfg, pretrained_path=a.ckpt)
    meta_path = os.path.join(a.root, 'meta', 'see2pick_episodes.jsonl')
    metas = {m['episode_index']: m for m in (json.loads(x) for x in open(meta_path))}
    ds = LeRobotDataset(a.repo_id, root=a.root, episodes=eps)
    hf = ds.hf_dataset.with_format('numpy')
    epi = np.asarray(hf['episode_index'])
    act_all = np.asarray(hf['action'])

    frames = {}  # (episode, offset) -> dataset index
    cube = {}
    lays = {}
    for e in eps:
        idx = np.nonzero(epi == e)[0]
        kc = int(np.nonzero(act_all[idx, 4] < 0.0)[0][0])
        for o in a.offsets:
            k0 = kc if a.anchor == 'close' else 0
            k = min(max(k0 + o, 0), len(idx) - 1)
            frames[(e, o)] = int(idx[k])
        m = metas[e]
        lay = scene.sample_layout(m['seed'])
        cube[e] = np.array(lay[f"{m['color']}_cube"][:3])
        lays[e] = lay

    use_env = ENV in cfg.input_features
    # 5-3: environment_state가 목표 색 one-hot이면(이름 red/green/blue) "좌표만 바꿈" 대신
    # "목표 색만 바꿈"을 잰다: 같은 이미지·state에서 one-hot을 다른 색으로 바꾸고,
    # 예측 이동을 같은 배치의 (그 색 큐브 − 원래 목표 큐브)에 투영한다.
    onehot = use_env and list(ds.meta.features[ENV].get('names') or []) == COLORS

    # 실험 E2: 손목 이미지가 입력이면 그 프레임의 원래 손목 이미지를 그대로 넣는다(위 카메라만 바꾼다)
    wrist_key = 'observation.images.wrist'
    use_wrist = wrist_key in cfg.input_features
    cur = {}

    def predict(img, state, env=None):
        obs = {
            'observation.images.top': img,
            'observation.state': state,
            'task': 'pick the cube',
        }
        if use_wrist:
            obs[wrist_key] = cur['wrist']
        if use_env:
            obs[ENV] = env
        with torch.inference_mode():
            b = pre(obs)
            ch = policy.predict_action_chunk(b)
            ch = post(ch)
        return ch.squeeze(0).cpu().float().numpy()

    items = {k: ds[v] for k, v in frames.items()}
    mean_img = {
        o: torch.stack([items[(e, o)]['observation.images.top'] for e in eps]).mean(0)
        for o in a.offsets
    }
    rows = []
    for e in eps:
        for o in a.offsets:
            it = items[(e, o)]
            if use_wrist:
                cur['wrist'] = it[wrist_key]
            st = it['observation.state']
            img = it['observation.images.top']
            env = it.get(ENV)
            pa, ca = close_target(predict(img, st, env))
            er, npx = erase_cubes(img)
            pc, cc = close_target(predict(er, st, env))
            pm, cm = close_target(predict(mean_img[o], st, env))
            if a.save_examples and o == a.offsets[0]:
                os.makedirs(a.save_examples, exist_ok=True)
                import PIL.Image as Image

                for tag, im in (('orig', img), ('erased', er), ('mean', mean_img[o])):
                    arr = (im.permute(1, 2, 0).numpy() * 255).clip(0, 255).astype(np.uint8)
                    Image.fromarray(arr).save(os.path.join(a.save_examples, f'ep{e}_{tag}.png'))
            base = {
                'episode': int(e),
                'seed': metas[e]['seed'],
                'offset': o,
                'cube': cube[e].round(4).tolist(),
                'pred_orig': pa.round(4).tolist(),
                'close_in_chunk_orig': ca,
                'err_orig_xy_mm': float(np.hypot(*(pa[:2] - cube[e][:2])) * 1e3),
                'err_orig_z_mm': float((pa[2] - cube[e][2]) * 1e3),
                'shift_erased_mm': float(np.linalg.norm(pc - pa) * 1e3),
                'shift_mean_mm': float(np.linalg.norm(pm - pa) * 1e3),
                'erased_px': npx,
                'swaps': [],
            }
            if onehot:
                base['goal_swaps'] = []
                for c2 in COLORS:
                    if c2 == metas[e]['color']:
                        continue
                    oh = torch.zeros(3)
                    oh[COLORS.index(c2)] = 1.0
                    pg, _ = close_target(predict(img, st, oh))
                    dgoal = np.array(lays[e][f'{c2}_cube'][:2]) - cube[e][:2]
                    base['goal_swaps'].append(
                        {
                            'colour': c2,
                            'dgoal_xy': dgoal.round(4).tolist(),
                            'dpred_xy': (pg[:2] - pa[:2]).round(4).tolist(),
                            'err_to_new_goal_xy_mm': float(
                                np.hypot(*(pg[:2] - np.array(lays[e][f'{c2}_cube'][:2]))) * 1e3
                            ),
                        }
                    )
            for e2 in eps:
                if metas[e2]['seed'] == metas[e]['seed']:
                    continue
                img2 = items[(e2, o)]['observation.images.top']
                pb, cb = close_target(predict(img2, st, env))
                comp = er.clone()
                m2 = cube_mask(img2, grow=3)
                comp[:, m2] = img2[:, m2]
                pe, _ = close_target(predict(comp, st, env))
                dcube_only = pe[:2] - pc[:2]
                if use_env and not onehot:
                    pf, _ = close_target(predict(img, st, items[(e2, o)][ENV]))
                    dcoord = (pf[:2] - pa[:2]).round(4).tolist()
                else:
                    dcoord = None
                dcube = cube[e2][:2] - cube[e][:2]
                # 같은 색(e의 목표 색) 큐브의 이동. one-hot 정책에서는 이것이 따라가야 할 이동이다.
                dsame = np.array(lays[e2][f"{metas[e]['color']}_cube"][:2]) - cube[e][:2]
                dpred = pb[:2] - pa[:2]
                base['swaps'].append(
                    {
                        'other_episode': int(e2),
                        'other_seed': metas[e2]['seed'],
                        'dcube_xy': dcube.round(4).tolist(),
                        'dcube_same_colour_xy': dsame.round(4).tolist(),
                        'dpred_xy': dpred.round(4).tolist(),
                        'slope': float(dpred @ dcube / (dcube @ dcube)),
                        'dpred_cube_only_xy': dcube_only.round(4).tolist(),
                        'slope_cube_only': float(dcube_only @ dcube / (dcube @ dcube)),
                        'dpred_coord_only_xy': dcoord,
                    }
                )
            rows.append(base)
            print(
                f"ep {e} off {o}: err {base['err_orig_xy_mm']:.1f} mm, "
                f"erase {base['shift_erased_mm']:.1f}, mean {base['shift_mean_mm']:.1f}, "
                f"slope med {np.median([s['slope'] for s in base['swaps']]):.3f} "
                f"cube-only {np.median([s['slope_cube_only'] for s in base['swaps']]):.3f}",
                flush=True,
            )

    dc = np.array([s['dcube_xy'] for r in rows for s in r['swaps']])
    dp = np.array([s['dpred_xy'] for r in rows for s in r['swaps']])
    pooled = float((dp * dc).sum() / (dc * dc).sum())
    dq = np.array([s['dpred_cube_only_xy'] for r in rows for s in r['swaps']])
    pooled_cube = float((dq * dc).sum() / (dc * dc).sum())
    ds_ = np.array([s['dcube_same_colour_xy'] for r in rows for s in r['swaps']])
    pooled_same = float((dp * ds_).sum() / (ds_ * ds_).sum())
    pooled_cube_same = float((dq * ds_).sum() / (ds_ * ds_).sum())
    pooled_goal = None
    if onehot:
        gg = np.array([g['dgoal_xy'] for r in rows for g in r['goal_swaps']])
        gp = np.array([g['dpred_xy'] for r in rows for g in r['goal_swaps']])
        pooled_goal = float((gp * gg).sum() / (gg * gg).sum())
    pooled_coord = None
    if use_env and not onehot:
        dk = np.array([s['dpred_coord_only_xy'] for r in rows for s in r['swaps']])
        pooled_coord = float((dk * dc).sum() / (dc * dc).sum())
    per_off = {}
    for o in a.offsets:
        rr = [r for r in rows if r['offset'] == o]
        d1 = np.array([s['dcube_xy'] for r in rr for s in r['swaps']])
        d2 = np.array([s['dpred_xy'] for r in rr for s in r['swaps']])
        d3 = np.array([s['dcube_same_colour_xy'] for r in rr for s in r['swaps']])
        dg = np.array([g['dgoal_xy'] for r in rr for g in r.get('goal_swaps', [])])
        per_off[str(o)] = {
            'n_swaps': len(d1),
            'pooled_slope': float((d2 * d1).sum() / (d1 * d1).sum()),
            'median_slope': float(np.median([s['slope'] for r in rr for s in r['swaps']])),
            'pooled_slope_cube_only': float(
                (np.array([s['dpred_cube_only_xy'] for r in rr for s in r['swaps']]) * d1).sum()
                / (d1 * d1).sum()
            ),
            'pooled_slope_cube_only_same_colour': float(
                (np.array([s['dpred_cube_only_xy'] for r in rr for s in r['swaps']]) * d3).sum()
                / (d3 * d3).sum()
            ),
            'pooled_slope_goal_only': (
                float(
                    (np.array([g['dpred_xy'] for r in rr for g in r['goal_swaps']]) * dg).sum()
                    / (dg * dg).sum()
                )
                if onehot
                else None
            ),
            'median_err_orig_xy_mm': float(np.median([r['err_orig_xy_mm'] for r in rr])),
            'median_shift_erased_mm': float(np.median([r['shift_erased_mm'] for r in rr])),
            'median_shift_mean_mm': float(np.median([r['shift_mean_mm'] for r in rr])),
        }
    out = {
        'ckpt': a.ckpt,
        'episodes': eps,
        'n_frames': len(rows),
        'n_swaps': len(dc),
        'pooled_slope': pooled,
        'median_slope': float(np.median([s['slope'] for r in rows for s in r['swaps']])),
        'pooled_slope_cube_only': pooled_cube,
        'pooled_slope_coord_only': pooled_coord,
        'pooled_slope_same_colour': pooled_same,
        'pooled_slope_cube_only_same_colour': pooled_cube_same,
        'pooled_slope_goal_only': pooled_goal,
        'env_is_goal_onehot': onehot,
        'median_slope_cube_only': float(
            np.median([s['slope_cube_only'] for r in rows for s in r['swaps']])
        ),
        'median_abs_dcube_mm': float(np.median(np.linalg.norm(dc, axis=1)) * 1e3),
        'median_abs_dpred_mm': float(np.median(np.linalg.norm(dp, axis=1)) * 1e3),
        'median_err_orig_xy_mm': float(np.median([r['err_orig_xy_mm'] for r in rows])),
        'median_err_orig_z_mm': float(np.median([r['err_orig_z_mm'] for r in rows])),
        'median_shift_erased_mm': float(np.median([r['shift_erased_mm'] for r in rows])),
        'median_shift_mean_mm': float(np.median([r['shift_mean_mm'] for r in rows])),
        'close_in_chunk_frac': float(np.mean([r['close_in_chunk_orig'] for r in rows])),
        'per_offset': per_off,
        'uses_env_state': use_env,
        'rows': rows,
    }
    json.dump(out, open(a.out, 'w'), indent=1)
    print(json.dumps({k: v for k, v in out.items() if k not in ('rows', 'episodes')}, indent=1))


if __name__ == '__main__':
    main()
