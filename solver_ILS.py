#!/usr/bin/env python3

import sys
import math
import random

from common import print_tour, read_input

from solver_insertion import solve_by_insertion

def solve(cities):
    dist = dist_calculator(cities)
    # 初期解の生成（優秀な挿入法をスタート地点にします）
    initial_path = solve_by_insertion(cities, dist, 0)
    
    # ILSの実行（イテレーション回数は実行時間を見ながら調整します）
    best_path = ils_search(cities, dist, initial_path, n_iter=50)
    
    return best_path

# 任意の2都市間の距離を計算する.
# 引数: cities
# 2重リストdistを返す.
# distの初期値はf"inf"とし、同じ都市を指す場所には0ではなくf"inf"のままにする.
def dist_calculator(cities):
    N = len(cities)
    dist = [[float('inf')]*N for _ in range(N)]
    for i in range(N):
        for j in range(N):
            if i == j:
                continue
            dist[i][j] = math.dist(cities[i], cities[j])
    return dist

def two_opt(path, dist, neighbors):
    N = len(path)

    # 逆引き配列の初期化：pos[都市番号] = path内のインデックス
    pos = [0] * N
    for idx in range(N):
        pos[path[idx]] = idx

    while True:
        count = 0
        for i in range(N - 2):
            A = path[i]
            B = path[i + 1]

            # Aの近くにある都市Cだけを狙い撃ちする
            for C in neighbors[A]:
                j = pos[C]
                
                # 元の2-optと同じく、i+2 <= j < N の条件を満たすものだけ処理
                if not (i + 2 <= j < N):
                    continue

                D = path[(j + 1) % N]
                
                l1 = dist[A][B]
                l2 = dist[C][D]
                l3 = dist[A][C]
                l4 = dist[B][D]
                
                if l1 + l2 > l3 + l4:
                    # 繋ぎ変え（配列の反転）
                    path[i+1 : j+1] = reversed(path[i+1 : j+1])
                    
                    # 逆引き配列の更新（反転して位置が変わった区間だけ更新する）
                    for k in range(i+1, j+1):
                        pos[path[k]] = k
                        
                    count += 1
                    break # Bが変わったのでAに対する探索を打ち切り、次のiへ進む

        if count == 0:
            break
            
    return path

# 与えられた経路の総距離を計算
def calc_total_distance(path, dist):
    N = len(path)
    total = sum(dist[path[i]][path[(i+1)%N]] for i in range(N))
    return total

# キック関数（破壊）
# 4本の辺を強制的に切って、全く違う順で繋ぎ直す
def double_bridge(curr_path):
    # curr_path = [0,1,2,3,4,5,6,7,8,9]
    # A = [0,1]
    # B = [2,3,4]
    # C = [5,6]
    # D = [7,8,9]
    # これを A+D+C+B の順でくっつける
    # new_path = [0,1,7,8,9,5,6,2,3,4]

    n = len(curr_path)

    # 0 < i < j < k < N となるランダムな3つの数値i,j,kを取得
    i,j,k = sorted(random.sample(range(1,n), 3))

    # 4つのブロックに分割
    A = curr_path[0:i]
    B = curr_path[i:j]
    C = curr_path[j:k]
    D = curr_path[k:]

    # A -> D -> C -> B の順で結合
    new_path = A + D + C + B

    return new_path

# 初期温度の計算
def calculate_initial_temperature(curr_path, dist, neighbors, p0=0.5):
    # p0: 改悪を許容する確率. デフォルト0.5に設定.
    N=len(curr_path)
    # 距離が悪化した時の差分をメモするリスト.
    worse_diffs = []
    # curr_path の総距離
    curr_dist = calc_total_distance(curr_path, dist)
    # 100回繰り返す.
    for _ in range(100):
        # ランダムに選んだ二点をひっくり返して得られた近傍とその経路の総距離
        new_path = two_opt(curr_path, dist, neighbors)
        new_dist = calc_total_distance(new_path, dist)
        # 距離の差分
        diff = new_dist - curr_dist

        # 距離が伸びてたら悪化したときのリストに記録.
        if diff > 0:
            worse_diffs.append(diff)
    
    # メモした悪化幅の平均値を計算
    ave_worse_diff = sum(worse_diffs) / len(worse_diffs)

    # 数式から温度を逆算
    # T0 = - 解の悪化幅の平均 / ln(p0)
    T0 = - ave_worse_diff / math.log(p0)

    return T0


# 反復局所探索法（ils+焼きなまし法）
def ils_search(cities, dist, initial_path, n_iter=50, initial_T=100.0, cooling_rate=0.99):
    neighbors = compute_neighbors(cities, dist, 30)

    # まず初期回路を2-optで局所最適化する
    curr_path = two_opt(initial_path, dist, neighbors)
    curr_dist = calc_total_distance(curr_path, dist)

    initial_T = calculate_initial_temperature(curr_path, dist, neighbors)

    best_path = curr_path
    best_dist = curr_dist

    T = initial_T

    for _ in range(n_iter):
        # キック: 常にcurr_pathを起点とする!
        # kicked_path = double_bridge(curr_path)

        kicked_path = curr_path[:]
        for _ in range(3):
            kicked_path = double_bridge(kicked_path)

        # 局所探索
        new_path = two_opt(kicked_path, dist, neighbors)
        new_dist = calc_total_distance(new_path, dist)

        # 差分計算
        diff = new_dist - curr_dist

        # 更新判定
        if diff < 0 or random.random() < math.exp(-diff / T):
            curr_path = new_path
            curr_dist = new_dist

            if curr_dist < best_dist:
                best_path = curr_path
                best_dist = curr_dist
        T *= cooling_rate
        print(best_dist)

    return best_path

# K-近傍リストの事前計算
# 全ての都市ペアを試すのではなく、物理的に近い上位 K 個の都市にターゲットを絞るのが目的(20-50が一般的らしい)
def compute_neighbors(cities, dist, K=15):
    N = len(cities)
    neighbors = []
    for i in range(N):
        # 都市iから近い順にインデックスを並び替える
        # 自分自身が先頭に来るので、[1:K+1]で上位K個を取得する
        sorted_cities = sorted(range(N), key=lambda x: dist[i][x])
        neighbors.append(sorted_cities[1:K+1])
    return neighbors

