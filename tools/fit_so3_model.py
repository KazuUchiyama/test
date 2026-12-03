#!/usr/bin/env python3
"""FEA の結果から、SO(3) 多項式モデル（p190h1_hardware が読む形式）を当てはめる。

入力 CSV（1 行目は見出し）:
    qw,qx,qy,qz,v0,v1,...
  qw..qz : そのときの姿勢（単位四元数。入力ロータ用なら入力ロータ、出力用なら出力ボウルの姿勢）
  v0..   : その姿勢での値
           flux_in     … 96 コイルそれぞれの鎖交磁束 [Wb]（磁石だけの解析）。列はコイル番号 0〜95 の順
           flux_direct … 出力ボウルの磁石による 96 コイルの鎖交磁束 [Wb]
           hall_in     … HALL_IN_0〜8 の ADC 入力電圧 [V]
           hall_out    … HALL_OUT_0〜20 の ADC 入力電圧 [V]

使い方:
    python3 fit_so3_model.py fea_flux_in.csv --degree 4 --out models/flux_in.txt
    python3 fit_so3_model.py hall_out.csv --degree 4 --ridge 1e-8 --out models/hall_out.txt

特徴量は回転行列 R の 9 成分の degree 次以下の単項式。degree 次以下の多項式は Wigner D 関数
（l ≤ degree）と同じ関数空間を張る。特徴数は degree 4 で 715 なので、姿勢の点数がそれより少ないときは
--ridge を大きめにするか degree を下げる。p190h1_hardware と同じ並び順にしてあるので、並びは変えないこと。
"""
import argparse
import itertools
import sys

import numpy as np


def quat_to_R(q):
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    w, x, y, z = q.T
    R = np.empty((len(q), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z)
    R[:, 0, 1] = 2 * (x * y - w * z)
    R[:, 0, 2] = 2 * (x * z + w * y)
    R[:, 1, 0] = 2 * (x * y + w * z)
    R[:, 1, 1] = 1 - 2 * (x * x + z * z)
    R[:, 1, 2] = 2 * (y * z - w * x)
    R[:, 2, 0] = 2 * (x * z - w * y)
    R[:, 2, 1] = 2 * (y * z + w * x)
    R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def monomials(degree):
    out = []
    for d in range(degree + 1):
        out.extend(itertools.combinations_with_replacement(range(9), d))
    return out


def features(R, degree):
    x = R.reshape(len(R), 9)  # 行優先 r00 r01 r02 r10 ...
    mono = monomials(degree)
    phi = np.ones((len(R), len(mono)))
    for i, m in enumerate(mono):
        for idx in m:
            phi[:, i] *= x[:, idx]
    return phi


def fit(phi, Y, ridge):
    # 正規方程式にリッジ項を足して解く（係数: 出力数 × 特徴数）
    A = phi.T @ phi
    A[np.diag_indices_from(A)] += ridge * (np.trace(A) / A.shape[0])
    return np.linalg.solve(A, phi.T @ Y).T


def save(path, degree, C):
    with open(path, "w") as f:
        f.write("# p190h1 SO3PolyModel\n")
        f.write(f"degree {degree}\noutputs {C.shape[0]}\nfeatures {C.shape[1]}\n")
        for row in C:
            f.write(" ".join(f"{v:.17g}" for v in row) + "\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--degree", type=int, default=4)
    ap.add_argument("--ridge", type=float, default=1e-9)
    ap.add_argument("--holdout", type=float, default=0.2, help="検証用に取り分ける割合（0 なら検証しない）")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)

    data = np.loadtxt(a.csv, delimiter=",", skiprows=1, ndmin=2)
    q, Y = data[:, :4], data[:, 4:]
    R = quat_to_R(q)
    phi = features(R, a.degree)
    n = len(R)
    print(f"姿勢 {n} 点、出力 {Y.shape[1]} 本、特徴 {phi.shape[1]} 個（degree {a.degree}）")

    if 0 < a.holdout < 1 and n >= 10:
        rng = np.random.default_rng(0)
        idx = rng.permutation(n)
        k = max(1, int(n * a.holdout))
        test, train = idx[:k], idx[k:]
        C = fit(phi[train], Y[train], a.ridge)
        err = phi[test] @ C.T - Y[test]
        scale = np.std(Y, axis=0) + 1e-30
        rel = np.sqrt(np.mean(err ** 2, axis=0)) / scale
        print(f"検証（{k} 点）: 相対 RMS 誤差 平均 {rel.mean():.2e}、最大 {rel.max():.2e}（出力 {rel.argmax()}）")

    C = fit(phi, Y, a.ridge)
    err = phi @ C.T - Y
    print(f"全点での RMS 誤差: {np.sqrt(np.mean(err ** 2)):.3e}")
    save(a.out, a.degree, C)
    print(f"書き出し: {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
