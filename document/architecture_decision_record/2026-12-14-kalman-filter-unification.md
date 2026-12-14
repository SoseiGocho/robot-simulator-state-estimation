# カルマンフィルタの統合：単一の KalmanFilter クラスの採用 (2026-12-14)

- **Status:** Accepted

## Context

本プロジェクトの本質は、「データ同化状態推定器（EKF・線形 KF）がノイズ／誤差条件下でどう挙動し、どう異なるか」を比較評価することである。2クラス構成（`ExtendedKalmanFilter` / `LinearKalmanFilter`）は KF 実装計画（`document/plan/2026-12-11-kf.md`）で確立された。当時の KF は手書きの固定線形モデル `x̂ = F_lin·x̂ + b` を用い、EKF（カレント推定値まわりの線形化）とは実質的に異なるアルゴリズムだった。

その後の2つの変化が、この差異を消した：

1. Kinematics + Integrator フレームワークの採用（ADR `2026-12-13-kinematics-integrator.md`）が、連続時間 ODE と離散化スキームを分離した。
2. PR #9 による `LinearKalmanFilter` の再表現（`document/plan/2026-12-14-lkf-integrator-reexpression.md`）が、KF の既定 Integrator を `EulerIntegrator(LinearizedUnicycleKinematics)` にした。

結果として両クラスは `predict()`・`update()`・メンバ変数が**完全一致**になった（設計レビュー発見事項 #3：クラス本体 約100行の重複）。実質的な差分はコンストラクタの既定 Integrator 引数のみである：

- `ExtendedKalmanFilter`: `EulerIntegrator(UnicycleKinematics)` — カレント推定値まわりの線形化
- `LinearKalmanFilter`: `EulerIntegrator(LinearizedUnicycleKinematics)` — θ=0 周りの固定線形化

旧 KF の手書き `F_lin·x + b` も `EulerIntegrator(LinearizedUnicycleKinematics)` と厳密に等しい：`LinearizedUnicycleKinematics` の導関数は `(v, v·θ, ω)`、Euler ヤコビアンは `I + J(0)·dt = [[1,0,0],[0,1,v·dt],[0,0,1]] = F_lin`（等価性の導出は再表現計画を参照）。`test_kf.cpp` の `MatchesEKFWithSameIntegrator` テストも、同一 Integrator を注入した両クラスの挙動一致をすでに証明している。

つまり「線形 KF」はもはや独立したアルゴリズムではなく、**固定線形化モデルで構成されたカルマンフィルタ**である。EKF / KF の区別はクラスではなくモデル構成（ファクトリ）に帰すべきである。

## Decision

**単一の `KalmanFilter` クラスに統合する**（新ヘッダ `include/robot_simulator_state_estimation/kalman_filter.hpp`）：

- `class KalmanFilter final : public StateEstimator`。本体は現行 `ExtendedKalmanFilter` そのままで、既定 Integrator は `EulerIntegrator(UnicycleKinematics)` のまま（4引数構築を維持）。
- ファクトリ `create_state_estimator` は両型とも Integrator を明示的に注入し、モデル選択を利用箇所で可視化する：
  - `type "ekf"` → `EulerIntegrator(UnicycleKinematics)`
  - `type "kf"` → `EulerIntegrator(LinearizedUnicycleKinematics)`
- 設定文字列 "ekf" / "kf"・CLI フラグ・JSON スキーマは不変。実験挙動（KF の θ=0 固定線形化による発散を含む — 比較実験の要点）は要素単位で保存する。
- `ExtendedKalmanFilter` と `LinearKalmanFilter` は削除する。

却下した代替：

- **`ExtendedKalmanFilter` の名前を残して `LinearKalmanFilter` のみ削除**: 差分は最小だが、線形モデルで構成したフィルタを "Extended" と呼び、ファクトリの `type "kf"` → `ExtendedKalmanFilter` が読者を誤解させる。
- **両名前を残し `LinearKalmanFilter` を薄い継承クラスにする**: 公開 API 名は保てるが、同一アルゴリズムに2つの名前が残り、Kinematics/Integrator 再編で解消したばかりの概念的分裂を温存する。

この決定は `document/plan/2026-12-11-kf.md` が確立した2クラス構成（`LinearKalmanFilter` クラスの存在）を**覆す**。Kinematics + Integrator の ADR（`2026-12-13-kinematics-integrator.md`）は有効なままであり、本決定は其上に乗る。

## Consequences

**利点:**

- 約100行の重複クラス本体が消滅し、カルマン更新・Q 構築・θ wrap の修正点が1处になる。
- 「EKF と KF の違いは線形化モデルの選択」という概念モデルがコード上で直接表現される。
- 新たな推定器（例: UKF）の追加が、フィルタ本体のコピーではなく兄弟クラスとして追加しやすくなる。

**コスト／トレードオフ:**

- 公開クラスの削除は API 破壊だが、pre-1.0 かつ外部利用者なし（Python ツールは CLI 経由）であるため許容する。
- ファクトリは型ごとに正しい Integrator を注入しなければならない。"kf" で線形化 Integrator の注入を忘れると静かに EKF 化し、比較実験の要点である発散挙動が失われる。挙動ベースのファクトリテストでこれを固定する（実装計画参照）。
- スコープ外: Q 構築の3つ目のコピー（`GaussianProcessNoise::covariance()`、レビュー発見事項 #4）と、プロセス／GPS の RNG シード相関（発見事項 #6）は別問題として別途扱う。

実装計画: `document/plan/2026-12-14-kalman-filter-unification.md`。