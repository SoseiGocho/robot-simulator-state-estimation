# モーションモデルの再編：Kinematics + Integrator フレームワークの採用 (2026-12-13)

- **Status:** Accepted

## Context

本プロジェクトの本質は、「データ同化状態推定器（EKF・線形 KF）がノイズ／誤差条件下でどう挙動し、どう異なるか」を比較評価することである。コードベース設計レビューで、現行モーションモデルに次の設計上の欠陥が見つかった。**同じユニサイクル・モデルが 3 か所にハードコードされている**:

1. `MotionModel::predict`（`motion_model.hpp`）— Euler 離散化が直書き（`x ← x + v cosθ dt` ほか）。
2. `ExtendedKalmanFilter::predict`（`extended_kalman_filter.hpp`）— ヤコビアン F を手書き（`[[1,0,−v sinθ dt],[0,1,v cosθ dt],[0,0,1]]`）。
3. `LinearKalmanFilter::predict`（`linear_kalman_filter.hpp`）— θ=0 周りの固定線形化。

この三重化は、モーションモデルを変更する際に 3 か所の整合的な編集を要求し、ヤコビアンがモデルから黙って乖離し得る。さらに `MotionModel` は Euler 離散化をハードコードしているため、別の離散化（RK4・厳密解）へ容易に差し替えることができない。つまり**連続時間キネマティクス（ODE）と離散化スキームの分離**が存在しない。

EKF 実装計画（`2026-12-11-ekf.md`）は `MotionModel` に `jacobian()` メソッドを足さないことを明示的に決定していた。理由は「`MotionModel` の安定した契約を保つ」「EKF 専用の関心を `MotionModel` に漏らす」ためである。この前提はもはや成り立たない: `MotionModel` は再編されつつあり、ヤコビアンは EKF 専用の関心ではなく、モーションモデルの数学的契約の内在的な一部だからである。

さらに、本プロジェクトの目標（モデル不一致下でのフィルタ挙動の比較）は、シミュレータとフィルタを**非対称**にできることこそ便益を受ける。シミュレータは「真値」として利用可能な最も正確なモデル（厳密閉形式解）を使い、フィルタは現実的な離散化モデルを使うべきである。現在の Euler ハードコード方式ではこの非対称性を明確に表現できない。

## Decision

**Approach B: Kinematics + Integrator フレームワーク**を採用する（`MotionModel` にヤコビアンメソッドを足すだけの最小構成 Approach A は採用しない）。

**`Kinematics` 抽象インタフェース** — 連続時間 ODE の単一の真実源:
- `derivative(state, control)` → f(x, u): ODE の右辺。
- `jacobian(state, control)` → ∂f/∂x: f の状態に関する解析的ヤコビアン。

**`UnicycleKinematics`** — 具体的なユニサイクル・モデル:
- ODE: ẋ = v cosθ, ẏ = v sinθ, θ̇ = ω。
- ∂f/∂x は第 3 列のみ非零: `[[0,0,−v sinθ],[0,0,v cosθ],[0,0,0]]`。

**Integrator（離散化スキーム）** — `Kinematics` を消費する:
- `EulerIntegrator`: 汎用（任意の Kinematics で動作）。解析的ヤコビアン F = I + (∂f/∂x)·dt。
- `RK4Integrator`: 汎用。RK4 の 4 ステージをチェーンルールで合成した解析的ヤコビアン（各ステージ点で ∂f/∂x を評価）。
- `ExactIntegrator`: 特殊ケース・ユニサイクル専用閉形式（汎用の derivative/jacobian は経由しない）。sinc 安定化された弧公式を使う: s = sinc(ωdt/2) = sin(ωdt/2)/(ωdt/2) として
  - x₁ = x₀ + v·dt·cos(θ+ωdt/2)·s、y₁ = y₀ + v·dt·sin(θ+ωdt/2)·s、θ₁ = θ₀ + ωdt。
  - ヤコビアン F = `[[1,0,−v·dt·sin(θ+ωdt/2)·s],[0,1,v·dt·cos(θ+ωdt/2)·s],[0,0,1]]`。
  - sinc 形は ω→0 の 0/0 特異性を回避する（小さい |ωdt| では Taylor 展開を使用）。

**シミュレータとフィルタは Integrator を独立に選択する。** シミュレータは既定で `ExactIntegrator`（良好な真値）、フィルタは既定で離散化 Integrator（現実的モデル）。このデカップリングこそが、本プロジェクトの核心である非対称モデル不一致実験を可能にする。

**すべての Integrator は解析的ヤコビアンを使う**（数値微分は使わない）。Euler・RK4 のヤコビアンは Kinematics の解析的 ∂f/∂x から導出し、Exact のヤコビアンは閉形式である。

この決定は `2026-12-11-ekf.md` の「`MotionModel` に Jacobian メソッドを足さない」決定を**覆す**。その決定の前提は「`MotionModel` の契約を安定に保つ」「EKF 専用の関心を漏らさない」であったが、`MotionModel` を Kinematics + Integrator へ再編する今もはや成り立たない。ヤコビアンは EKF 専用の関心ではなく、モーションモデルの数学的契約の第一級の一部分である。

## Consequences

**利点:**
- ユニサイクル ODE の単一の真実源（`UnicycleKinematics`）。モデル／ヤコビアンの重複が解消される。
- シミュレータとフィルタが異なる Integrator をそれぞれ使えるため、モデル不一致実験（プロジェクトの本質）が可能になる。
- RK4 を中間離散化として、厳密解を真値として利用できる。
- 拡張可能: 新しいキネマティクス（例: car-like）や Integrator を既存コードに触れずに追加できる。
- ヤコビアンがモデルと一致することが保証される（両方とも同じ Kinematics から導出されるため）。

**コスト／トレードオフ:**
- 移動部品が増える: Kinematics + Integrator の抽象は、現在の単一 `MotionModel` に比べて間接層を追加する。
- `ExactIntegrator` はユニサイクル専用（他のキネマティクスには一般化しない）。汎用 Integrator ではなく特殊ケースである。
- 文書化済みの決定（EKF 計画）を覆すため、その旨を明示的に記録する必要がある。
- 既存テスト（`test_ekf.cpp`・`test_kf.cpp`）は Euler 離散化の期待値をハードコードしており、更新が必要になる。
- `LinearKalmanFilter` の θ=0 固定線形化は意図されたモデル不一致機能である。その発散挙動は比較実験の狙いそのものなので、挙動は保存しつつ実装を新フレームワークで再表現するかどうかは実装計画で決める（本 ADR のスコープ外）。