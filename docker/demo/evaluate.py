#!/usr/bin/env python3
"""Score a DB-TSDF mesh with the unmodified SHINE-Mapping evaluator.

DB-TSDF Tables I and II are computed with the SHINE-Mapping pipeline
(eval/eval_utils.py, eval/evaluator.py); the presets below are its values.
Prints Acc / Comp / C-L1 in cm and Recall / F-score in %, next to the paper.
"""
import argparse
import json
import sys

import open3d as o3d

sys.path.insert(0, "/opt/shine_mapping/eval")
from eval_utils import eval_mesh  # noqa: E402  (path set above)

PRESETS = {
    # threshold, truncation_acc, truncation_com (m): SHINE eval/evaluator.py
    "mai": (0.1, 0.2, 2.0),
    "college": (0.2, 0.4, 2.0),
}
# DB-TSDF rows: Acc, Comp, C-L1 (cm), Recall, F-score (%)
PAPER = {
    "mai": (1.7, 4.6, 3.1, 93.6, 96.6),
    "college": (9.1, 10.7, 9.9, 92.4, 91.3),
}
# Pass limits, fixed before the first mapping run:
# C-L1 at most (cm), Recall at least (%), F-score at least (%)
LIMITS = {
    "mai": (4.1, 90.6, 93.6),
    "college": (11.9, 89.4, 88.3),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", choices=sorted(PRESETS), required=True)
    parser.add_argument("--mesh", required=True)
    parser.add_argument("--gt", required=True)
    parser.add_argument("--label", default="DB-TSDF")
    parser.add_argument("--json", help="also write the metrics to this file")
    args = parser.parse_args()

    o3d.utility.random.seed(0)
    threshold, trunc_acc, trunc_com = PRESETS[args.dataset]
    res = eval_mesh(args.mesh, args.gt, down_sample_res=0.02,
                    threshold=threshold, truncation_acc=trunc_acc,
                    truncation_com=trunc_com, gt_bbx_mask_on=True)
    ours = (100 * res["MAE_accuracy (m)"], 100 * res["MAE_completeness (m)"],
            100 * res["Chamfer_L1 (m)"], res["Recall [Completeness] (%)"],
            res["F-score (%)"])
    print(f"[eval] {args.dataset:8s} {'':14s} Acc   Comp   C-L1  Recall  F-score"
          f"   (cm, % at {100 * threshold:.0f} cm)")
    for name, row in ((args.label, ours), ("paper", PAPER[args.dataset])):
        print("[eval] {:8s} {:12s} {:5.1f}  {:5.1f}  {:5.1f}  {:6.1f}  {:7.1f}"
              .format("", name, *row))
    print(f"[eval] precision {res['Precision [Accuracy] (%)']:.1f} %")

    max_cl1, min_recall, min_f = LIMITS[args.dataset]
    checks = {
        f"C-L1 <= {max_cl1}": ours[2] <= max_cl1,
        f"Recall >= {min_recall}": ours[3] >= min_recall,
        f"F-score >= {min_f}": ours[4] >= min_f,
    }
    for text, good in checks.items():
        print(f"[eval] {'ok  ' if good else 'MISS'} {text}")
    if args.json:
        with open(args.json, "w", encoding="utf-8") as handle:
            json.dump({k: float(v) for k, v in res.items()}, handle, indent=1)
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
