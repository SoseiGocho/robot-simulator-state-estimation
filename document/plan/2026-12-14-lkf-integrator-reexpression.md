# LinearKalmanFilter の Kinematics/Integrator 再表現 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** `LinearKalmanFilter` を Kinematics + Integrator フレームワークで再表現し、Integrator のコンストラクタ注入を受け付ける（既定は θ=0 固定線形化 + Euler）。既存の KF の挙動は要素単位で保存する。

**Architecture:** `kinematics.hpp` に `LinearizedUnicycleKinematics`（`derivative = J(θ=0)·x + f(θ=0, u)`、`jacobian = 定数 J(θ=0)`）を追加する。KF のコンストラクタに EKF と同一形式の第5既定引数 `integrator`（既定 `EulerIntegrator(LinearizedUnicycleKinematics)`）を足し、`predict` を EKF と構造的に同一の順序（F は予測前の推定で jacobian → step → θ wrap → P 伝播）に書き換える。

**Tech Stack:** C++20, CMake（preset）, Eigen3, GoogleTest

**Spec:** `document/architecture_decision_record/2026-12-13-kinematics-integrator.md`（Consequences が KF 再表現の判断を実装計画に委譲）。背景は `document/plan/2026-12-13-kinematics-integrator.md` の設計決定 3・Out of Scope 4。

## Global Constraints

- KF の θ=0 固定線形化による発散挙動は要素単位で保存すること（KF vs EKF 比較実験の要点）。線形化は推定とともに動かさない。
- `test/test_kf.cpp` の既存テストは**一切変更せずに**パスすること（挙動保存の証明）。
- KF の `predict` は EKF と構造的に同一: (1) `F = integrator_->jacobian(x_, control, dt)` は予測**前**の推定で評価、(2) `x_ = integrator_->step(...)`、(3) `detail::normalize_angle` で θ を wrap、(4) `P_ = F * P_ * F.transpose() + Q`（`Q = diag(q^2 * dt)` は毎回再構築）。
- 既定モデルは `EulerIntegrator(LinearizedUnicycleKinematics)`。コンストラクタの既存 4 引数呼び出しはそのままコンパイルが通ること（第5引数は既定値）。
- `LinearizedUnicycleKinematics::jacobian` は状態（特に θ）に依存しない定数。v = u[0] のみで変わる。
- C++20 のみ。必ず preset（debug）を使う。ビルド出力は `build/debug`。
- 新規ファイルは作らない（`kinematics.hpp` / `linear_kalman_filter.hpp` / `test_kinematics.cpp` / `test_kf.cpp` の変更のみ）→ ホワイトリスト `.gitignore`・`test/CMakeLists.txt`・`AGENTS.md` の変更は不要。

## 等価性の導出（レビュー用・実装はテストに従う）

単輪 ODE `f(x,u) = (v cosθ, v sinθ, ω)` の θ=0 での一次展開:

- `J(θ=0) = [[0,0,0],[0,0,v],[0,0,0]]`（第3列のみ非ゼロ、`J(1,2) = v`）
- `f(θ=0, u) = (v, 0, ω)`
- `LinearizedUnicycleKinematics::derivative(x, u) = J(θ=0)·x + f(θ=0, u) = (v, v·x[2], ω)`

Euler 離散化との対応:

- `step`: `x + dt·derivative = (x0 + v·dt, x1 + v·dt·x2, x2 + ω·dt)` ＝ 現行 KF の `F_lin·x + b`（`F_lin = [[1,0,0],[0,1,v·dt],[0,0,1]]`, `b = (v·dt, 0, ω·dt)`）と一致。
- `EulerIntegrator::jacobian = I + dt·J(θ=0) = F_lin` そのもの。よって共分散伝播も一致。

## Review Focus

- KF が move-only になる（`std::unique_ptr<Integrator>` メンバー追加）。コピー箇所の有無は全リポジトリを検証済み: factory の `std::make_unique<LinearKalmanFilter>` とテストのスタック構築のみで、コピーは存在しない（EKF は既に同プロパティ）。将来コピー箇所が増えてもコンパイルエラーで検出されるため、ランタイムテストは追加しない（確認済み）。
- `LinearizedUnicycleKinematics::jacobian` が θ に依存し出すと KF が静かに EKF 化し、発散挙動（比較実験の要点）が失われる。Task 1 の `JacobianIsConstantInState` が θ≠0 と θ=0 の両方で評価してこれを固定する。

---

### Task 1: LinearizedUnicycleKinematics の追加

**Files:**
- Modify: `include/robot_simulator_state_estimation/kinematics.hpp`
- Test: `test/test_kinematics.cpp`

**Interfaces:**
- Consumes: `Kinematics` 基底（`virtual State derivative(const State&, const Control&) const`、`virtual Eigen::Matrix3d jacobian(const State&, const Control&) const`）
- Produces: `class LinearizedUnicycleKinematics final : public Kinematics`（引数なしコンストラクタ）。Task 2 が既定 Integrator の構築に使う。

- [x] **Step 1: 失敗するテストを書く**（`test/test_kinematics.cpp` に追加）

```cpp
// LinearizedUnicycleKinematics: derivative = J(0)*x + f(0, u) = (v, v*theta, w).
TEST(LinearizedUnicycleKinematicsTest, DerivativeIsAffineLinearization) {
    rsse::LinearizedUnicycleKinematics k;
    // x = (1, 2, 0.7), u = (v=2, w=0.5): derivative = (2, 2*0.7, 0.5) = (2, 1.4, 0.5).
    EXPECT_TRUE(k.derivative(rsse::State{1.0, 2.0, 0.7}, rsse::Control{2.0, 0.5})
                    .isApprox(rsse::State{2.0, 1.4, 0.5}, 1e-12));
}

// jacobian is the constant J(0) = [0,0,0; 0,0,v; 0,0,0]: it depends on v but
// not on the state (in particular, evaluated at theta = 0.7 it equals the
// theta = 0 value), which is what keeps the KF's linearization fixed.
TEST(LinearizedUnicycleKinematicsTest, JacobianIsConstantInState) {
    rsse::LinearizedUnicycleKinematics k;
    Eigen::Matrix3d expected = Eigen::Matrix3d::Zero();
    expected(1, 2) = 2.0;  // v = 2
    const rsse::Control u{2.0, 0.5};
    EXPECT_TRUE(k.jacobian(rsse::State{1.0, 2.0, 0.7}, u).isApprox(expected, 1e-12));
    EXPECT_TRUE(k.jacobian(rsse::State::Zero(), u).isApprox(expected, 1e-12));
}
```

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_kinematics && ctest --preset debug -R test_kinematics`
Expected: `LinearizedUnicycleKinematics` 未定義によるコンパイルエラー（valid な RED）。

- [x] **Step 3: `include/robot_simulator_state_estimation/kinematics.hpp` に `LinearizedUnicycleKinematics` を実装する**

`UnicycleKinematics` の直後に追加する。クラスコメントには「θ=0 回りの固定線形化 `dx/dt = J(0)·x + f(0, u)`。線形化は推定とともに動かず、この kinematics で構築したフィルタは θ の増大とともに真の非線形運動から発散する」ことと、`derivative = (v, v·θ, ω)`・`jacobian = 定数 J(0)`（`J(0)(1,2) = v`、状態に依存しない）ことを書く。本体:

```cpp
class LinearizedUnicycleKinematics final : public Kinematics {
public:
    // J(0)*x + f(0, u) = (v, v*theta, omega).
    State derivative(const State& state, const Control& control) const override {
        const double v = control[0];
        const double w = control[1];
        return State{v, v * state[2], w};
    }

    // Constant J(0): only the third column is nonzero, J(0)(1, 2) = v.
    // Independent of the state (in particular of theta).
    Eigen::Matrix3d jacobian(const State& state, const Control& control) const override {
        const double v = control[0];
        Eigen::Matrix3d j = Eigen::Matrix3d::Zero();
        j(1, 2) = v;
        return j;
    }
};
```

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_kinematics && ctest --preset debug -R test_kinematics`
Expected: PASS（新規 2 件 + 既存 `UnicycleKinematicsTest` 4 件）。

- [x] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/kinematics.hpp test/test_kinematics.cpp
git commit -m "[add] Add LinearizedUnicycleKinematics for fixed theta=0 linearization."
```

### Task 2: LinearKalmanFilter の Integrator 注入による再表現

**Files:**
- Modify: `include/robot_simulator_state_estimation/linear_kalman_filter.hpp`
- Test: `test/test_kf.cpp`

**Interfaces:**
- Consumes: Task 1 の `LinearizedUnicycleKinematics`、`Integrator` / `EulerIntegrator`（`integrator.hpp` は `kinematics.hpp` を取り込む）
- Produces: `LinearKalmanFilter(const State&, const Eigen::Matrix3d&, const Eigen::Matrix3d&, const Eigen::Matrix2d&, std::unique_ptr<Integrator> integrator = std::make_unique<EulerIntegrator>(std::make_unique<LinearizedUnicycleKinematics>()))`。`create_state_estimator` は無改修でこの既定を使う。

- [x] **Step 1: 失敗するテストを書く**（`test/test_kf.cpp` に追加。`#include <memory>` を追加する）

```cpp
// The KF uses the Integrator injected via the constructor (here Euler over the
// nonlinear unicycle kinematics instead of the default linearized model): with
// omega != 0 the nonlinear step differs from the linearized one, so this guards
// the injection path.
TEST(LinearKalmanFilterTest, PredictMatchesInjectedUnicycleEuler) {
    const rsse::State x0{0.0, 0.0, 0.0};
    rsse::LinearKalmanFilter kf(x0, Eigen::Matrix3d::Identity(),
                                Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero(),
                                std::make_unique<rsse::EulerIntegrator>(
                                    std::make_unique<rsse::UnicycleKinematics>()));
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::Control u{1.0, 0.5};  // omega != 0 distinguishes nonlinear from linearized
    rsse::State expected = x0;
    for (int k = 0; k < 50; ++k) {
        kf.predict(u, 0.01);
        expected = euler.step(expected, u, 0.01);
        EXPECT_TRUE(kf.state().isApprox(expected, kTol));
    }
}

// With the same Integrator injected, the KF and the EKF run identical predict
// and update code: the two filters differ only in their default Kinematics.
TEST(LinearKalmanFilterTest, MatchesEKFWithSameIntegrator) {
    const rsse::State x0{0.3, -0.2, 0.4};
    Eigen::Matrix3d P0;
    P0 << 4.0, 1.0, 0.0,
          1.0, 2.0, 0.5,
          0.0, 0.5, 3.0;
    Eigen::Matrix3d q_density = Eigen::Matrix3d::Zero();
    q_density(0, 0) = 0.1;
    q_density(1, 1) = 0.2;
    q_density(2, 2) = 0.3;
    Eigen::Matrix2d R;
    R << 0.25, 0.0, 0.0, 0.25;
    rsse::LinearKalmanFilter kf(x0, P0, q_density, R,
                                std::make_unique<rsse::EulerIntegrator>(
                                    std::make_unique<rsse::UnicycleKinematics>()));
    rsse::ExtendedKalmanFilter ekf(x0, P0, q_density, R,
                                   std::make_unique<rsse::EulerIntegrator>(
                                       std::make_unique<rsse::UnicycleKinematics>()));
    const rsse::Control u{1.0, 0.5};
    const rsse::Observation z{0.5, -0.1};
    for (int k = 0; k < 20; ++k) {
        kf.predict(u, 0.01);
        ekf.predict(u, 0.01);
        kf.update(z);
        ekf.update(z);
    }
    EXPECT_TRUE(kf.state().isApprox(ekf.state(), kTol));
    EXPECT_TRUE(kf.covariance().isApprox(ekf.covariance(), kTol));
}
```

注: `test_kf.cpp` は既に `extended_kalman_filter.hpp` と `integrator.hpp` を include 済み。θ は 50 step × ω=0.5 × dt=0.01 で 0.25 rad にとどまり wrap 発火なし（EKF の `PredictMatchesInjectedExactIntegrator` と同じ設計）。

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_kf && ctest --preset debug -R test_kf`
Expected: 第5引数（Integrator）を受け付けない現行 KF によるコンパイルエラー（valid な RED）。

- [x] **Step 3: `include/robot_simulator_state_estimation/linear_kalman_filter.hpp` を書き換える**

EKF（`extended_kalman_filter.hpp`）を鏡にする。変更点:

1. include に `<memory>` と `"robot_simulator_state_estimation/integrator.hpp"` を追加（`kinematics.hpp` は取り込み経由）。
2. クラスコメントを更新: 予測は Integrator の `step` で状態を進め、共分散は同一 Integrator の `jacobian`（予測前の推定での評価）で伝播する。既定の Integrator は `EulerIntegrator(LinearizedUnicycleKinematics)`＝θ=0 固定線形化。線形化が推定とともに動かないため θ の増大とともに発散する点は従来と同一、と書く。所有権の注記（`integrator` の所有はフィルタへ移動、省略時は既定）は EKF のコメント形式に倣う。
3. コンストラクタに第5既定引数 `std::unique_ptr<Integrator> integrator = std::make_unique<EulerIntegrator>(std::make_unique<LinearizedUnicycleKinematics>())` を追加し、メンバ初期化で `integrator_(std::move(integrator))`。
4. `predict` の手書き `F_lin`/`b` を次の EKF 同一順序に置き換える（Q 構築は不変）:

```cpp
const Eigen::Matrix3d F = integrator_->jacobian(x_, control, dt);
x_ = integrator_->step(x_, control, dt);
x_[2] = detail::normalize_angle(x_[2]);
P_ = F * P_ * F.transpose() + Q;
```

5. メンバに `std::unique_ptr<Integrator> integrator_;` を追加（`update` は不変）。

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_kf && ctest --preset debug -R test_kf`
Expected: PASS。**既存テスト（`PredictStraightLine` / `CovariancePropagation` / `ThetaStaysWrapped` / `DivergesFromNonlinearButStaysFinite` / update 系 / factory 系）は未変更で全てパスすること** — これが挙動保存の証明。`CovariancePropagation` の期待値 `{0.1, 0.05, 0.5}` と `F_lin·P0·F_linᵀ + Q` が new path でその通りになること。

続けて全体リグレッション: `ctest --preset debug`（factory / experiment_runner / noisy_simulator 等が KF を間接使用するため）。Expected: 全件 PASS。

- [x] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/linear_kalman_filter.hpp test/test_kf.cpp
git commit -m "[update] Re-express LinearKalmanFilter with an injectable Integrator."
```

### Task 3: 旧計画の Out of Scope 参照更新

**Files:**
- Modify: `document/plan/2026-12-13-kinematics-integrator.md`

**Interfaces:**
- Consumes: なし（ドキュメントのみ）
- Produces: なし

- [x] **Step 1: 旧計画の Out of Scope 4 に差し替え先を記す**

`4. **LinearKalmanFilter の新フレームワークでの再表現**: 現状維持（設計決定 3）。` の末尾に「（のち `2026-12-14-lkf-integrator-reexpression.md` で実装。設計決定 3 は歴史記録として残す。）」を補記する。設計決定 3 本文は変更しない（当時の判断の記録）。

- [x] **Step 2: コミットする**

```bash
git add document/plan/2026-12-13-kinematics-integrator.md
git commit -m "[update] Point the superseded LKF deferral at the re-expression plan."
```