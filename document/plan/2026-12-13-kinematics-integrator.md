# Kinematics + Integrator フレームワーク 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** ユニサイクル・モーションモデルの三重ハードコード（`MotionModel` の Euler 直書き・EKF の手書きヤコビアン・KF の固定線形化）を「連続時間キネマティクス（ODE）＋離散化スキーム（Integrator）」のフレームワークへ再編し、シミュレータが厳密解（既定 `ExactIntegrator`）、フィルタが離散化モデル（EKF 既定 `EulerIntegrator`）をそれぞれ独立に選ぶ非対称モデル不一致実験の構造を作る。

**Architecture:** 新規 `Kinematics` 抽象インタフェース（`derivative` / `jacobian`）がユニサイクル ODE の単一の真実源（`UnicycleKinematics`）を提供する。新規 `Integrator` 抽象インタフェース（`step` / `jacobian`）が Kinematics を消費し、`EulerIntegrator`（F = I + ∂f/∂x·dt）・`RK4Integrator`（4 ステージをチェーンルールで合成した解析的ヤコビアン）・`ExactIntegrator`（ユニサイクル専用閉形式・sinc 安定化弧公式）を実装する。`MotionModel` は削除する。シミュレータと EKF はコンストラクタ注入で Integrator を独立に選ぶ（設定／CLI からの選択は別計画）。

**Tech Stack:** C++20, CMake (preset), Eigen3, GoogleTest

**Spec:** `document/architecture_decision_record/2026-12-13-kinematics-integrator.md`（Status: Accepted）

## Global Constraints

以下は Spec（ADR）からそのままコピーした正確な値。全タスクの要件は暗黙にこの節を含む。

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）
- CMake 3.21 以上。必ず preset（debug / release）を使う。ビルド出力は `build/debug` / `build/release`
- サブモジュール（Eigen3 / nlohmann/json / GoogleTest）は `third_party/` 配下
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）。新規ファイルは必ず該当ディレクトリの `.gitignore` に `!/ファイル名` を追記する
- ユニサイクル ODE（単一の真実源 `UnicycleKinematics`、制御 u = (v, ω)）: **ẋ = v cosθ, ẏ = v sinθ, θ̇ = ω**
- ∂f/∂x は第 3 列のみ非零: **`[[0,0,−v sinθ],[0,0,v cosθ],[0,0,0]]`**
- `EulerIntegrator`: `step = x + f(x,u)·dt`、ヤコビアン **F = I + (∂f/∂x)·dt**
- `ExactIntegrator`（ユニサイクル専用閉形式・汎用の derivative/jacobian は経由しない）。s = sinc(ωdt/2) = sin(ωdt/2)/(ωdt/2) として
  - **x₁ = x₀ + v·dt·cos(θ+ωdt/2)·s、y₁ = y₀ + v·dt·sin(θ+ωdt/2)·s、θ₁ = θ₀ + ωdt**
  - ヤコビアン **F = `[[1,0,−v·dt·sin(θ+ωdt/2)·s],[0,1,v·dt·cos(θ+ωdt/2)·s],[0,0,1]]`**
  - 小さい |ωdt| では sinc の Taylor 展開用于回避 0/0 特異性
- `RK4Integrator`: 標準の 4 ステージ RK4。ヤコビアンは 4 ステージをチェーンルールで合成した解析的形（各ステージ点で ∂f/∂x を評価）
- **すべての Integrator は解析的ヤコビアンを使う**（実装での数値微分は使わない）
- シミュレータは既定で `ExactIntegrator`、EKF は既定で `EulerIntegrator`（コンストラクタ注入で独立に選択）
- **Integrator は θ を wrap しない**（汎用 Integrator は θ が第 3 成分と知らない）。シミュレータとフィルタは `detail::normalize_angle` で明示的に wrap し [−π, π] 不変式を保つ
- タスク依存: 1 → 2 → 3 → 4 → 5 → 6 → 7。順序厳守。**ただし Task 4（RK4）は Task 5〜7 に必要ない**（後続は Euler / Exact のみを使う）。RK4 を先送りする場合は Task 4 を却下し 5 へ進んでよい

## 前提（未コミットの変更を先にコミットする）

ADR・ADR テンプレート・AGENTS.md の ADR 運用追記は未コミット。本計画の `Spec:` がこの ADR を参照するため、実装着手前にまずコミットする:

```bash
git add AGENTS.md document/architecture_decision_record/
git commit -m "[add] Add ADR for the Kinematics + Integrator motion-model refactor."
```

## 設計決定と意図（計画レベル）

アーキテクチャ上の決定は Spec（ADR）に譲る。以下は本計画で下した計画レベルの決定（実装者が判断を復元できるよう、却下した選択肢と理由も含める）。

### 1. シミュレータの ExactIntegrator への切り替えは挙動変更（本計画に含む）

現状のシミュレータは Euler（`MotionModel`）。ADR は「シミュレータは既定で `ExactIntegrator`」と明示するため、これは挙動変更を伴う（ω≠0 で軌道が O(dt) 乖離、dt=0.01・10 s で約 1 cm）。**テストへの影響は検証済み**:
- `test_simulator.cpp` の全数値期待は ω=0 または v=0 の純並進／純回転ケースで、Exact と Euler は完全一致 → 不変。唯一のコード変更は `SetStateChangesTrajectory` の `MotionModel` 参照を新 API へ書き換えること（数値は不変）。
- `test_noisy_simulator.cpp` は NoisySimulator と Simulator の相対比較（両方とも Exact になる）→ 不変。
- `test_experiment_runner.cpp` の追従テストは純並進（ω=0）→ 不変。

却下した代替: **Exact への切替を別計画に延期**。ADR の中核決定（非対称）を実現せず、本計画の価値が半減するため却下。

### 2. EKF は EulerIntegrator を既定に保つ

現状の EKF は Euler（`MotionModel`）＋手書きヤコビアン。再編後も EKF は `EulerIntegrator` を使い、そのヤコビアン F = I + (∂f/∂x)·dt は手書き式と完全一致 → 挙動保存。シミュレータ（Exact）と EKF（Euler）が ω≠0 で意図された非対称の不一致を形成する。（のち `2026-12-14-integrator-config-selection.md` で覆す: 推定器の既定は RK4。ADR の『フィルタは離散化 Integrator を使う』原則は保存される。本節は歴史記録として残す。）

### 3. LinearKalmanFilter は現状維持（再表現しない）

KF の θ=0 回り固定線形化は意図されたモデル不一致機能（発散挙動が比較実験の狙いそのもの）。KF は `MotionModel::predict` を使わず（独自の F_lin·x + b）、`detail::normalize_angle` のみ利用する。したがって **include の差し替え（`motion_model.hpp` → `angle.hpp`）のみ**を行い、実装・挙動は変更しない。ADR はこの決定を実装計画に委ねており、ここでは「現状維持」と決定する。

却下した代替: **KF も新フレームワークで再表現**。発散挙動（比較実験の狙い）を守るため余計な変更にしかならず、却下。

### 4. Integrator の設定／CLI 選択は本計画のスコープ外

本計画は内部既定＋コンストラクタ注入のみを使う。Integrator を選択する JSON 設定キー・CLI フラグは後続（→ Out of Scope 1）。したがって `create_state_estimator`・`ExperimentRunner`・`NoisySimulator` は Integrator を渡さず（既定を使う）変更しない。

### 5. ファイル配置と所有権

- 新規 `kinematics.hpp`: `Kinematics` 抽象インタフェース＋`UnicycleKinematics`
- 新規 `integrator.hpp`: `Integrator` 抽象インタフェース＋`EulerIntegrator`＋`RK4Integrator`＋`ExactIntegrator`
- 新規 `angle.hpp`: `detail::normalize_angle` の移設（`motion_model.hpp` から）
- 削除 `motion_model.hpp`
- **所有権:** `EulerIntegrator` / `RK4Integrator` は Kinematics を `std::unique_ptr<Kinematics>` で所有する（プロジェクトの unique_ptr 慣習に合わせ、 dangling 参照を回避）。`ExactIntegrator` は Kinematics を不要（デフォルトコンストラクタ）。`Simulator` / `ExtendedKalmanFilter` は Integrator を `std::unique_ptr<Integrator>` で所有し、既定値はコンストラクタのデフォルト引数 `std::make_unique<...>()` で与える。これにより両クラスは move-only になる（コピー箇所がないことを実装時に確認する想定）。

### 6. テストの真値（ground truth）の選び方

- `test_ekf.cpp` の `PredictMatchesMotionModel` / `TracksConsistentTruth`: `EulerIntegrator` と比較（EKF と同一モデル＝「一貫モデル」の语义）。ω=0 なので数値は不変。
- `test_kf.cpp` の `DivergesFromNonlinearButStaysFinite`: 真値を `ExactIntegrator` で生成（最も正確な「真の非線形運動」で、シミュレータの新しい既定と一致）。緩い不等式（`final_gap > 1.0` 等）は成立する（検証済み: KF は直線、真値は弧で 10 s 後ギャップ ≈ 6）。

## Review Focus

- **Exact の sinc 0/0（ω→0）**: ω=0 で Exact は Euler と完全一致（s=1）でなければならない。Task 3 のテスト `MatchesEulerForZeroOmega` と Taylor 分岐テスト（`ZeroOmegaNoNaN`）で固定する。
- **θ wrap はシミュレータ／フィルタの責務（Integrator は wrap しない）**: シミュレータが wrap し忘れると θ が発散する。既存 `ThetaWrapsIntoMinusPiPiRange` / `FullTurnReturnsThetaToOriginalValue` が Task 5 でもパスすることで担保する。
- **EKF のヤコビアンは予測「前」の推定値で評価**（順序が重要）: step 後に F を評価すると共分散が誤る。Task 6 の `CovariancePropagation`（既存・維持）で担保する。
- **RK4 ヤコビアンの正しさ**: チェーンルール合成は誤りやすい。Task 4 のテストで、解析的ヤコビアンを `step` の数値（中心差分）ヤコビアンと照合して固定する（数値微分はテストの検証専用。実装は解析的）。
- **シミュレータ（Exact）vs EKF（Euler）の ω≠0 不一致**: 意図された挙動（プロジェクトの核心）でありバグではない。特定の不一致大きさを固定するテストは追加しない（確認済み・不要）。
- 上記以外に、ソフトウェアを使う人にとって噛みつきやすい未テストの失敗モードは確認済み・なし。

## Out of Scope（今回は実装しないこと）

以下は明示的にスコープ外。必要になったら別途計画を書くこと。

1. **Integrator の設定／CLI 選択**: シミュレータ／フィルタごとに Integrator を選ぶ JSON キー・CLI フラグ。後続計画。（のち `2026-12-14-integrator-config-selection.md` で実装。）
2. **`NoisySimulator` / `ExperimentRunner` への Integrator 注入**: 現状は `Simulator` / EKF の既定を使う。設定統合と同時に追加する。（のち `2026-12-14-integrator-config-selection.md` で実装。）
3. **その他のキネマティクス（car-like など）**: フレームワークは拡張可能だが、今回は `UnicycleKinematics` のみ。
4. **`LinearKalmanFilter` の新フレームワークでの再表現**: 現状維持（設計決定 3）。（のち `2026-12-14-lkf-integrator-reexpression.md` で実装。設計決定 3 は歴史記録として残す。）
5. **実装での数値微分**: 明示的に却下（すべて解析的ヤコビアン）。数値微分はテスト検証のみ。
6. **RNG シード相関の修正・θ wrap 不変条件の集約・Sensor 抽象など**: その他の設計レビュー指摘はそれぞれ別計画。

---

### Task 1: `Kinematics` + `UnicycleKinematics`

**Files:**
- Create: `include/robot_simulator_state_estimation/kinematics.hpp`
- Modify: `include/robot_simulator_state_estimation/.gitignore`（`!/kinematics.hpp` 追記）
- Test: `test/test_kinematics.cpp`（新規実行ファイル）
- Modify: `test/CMakeLists.txt`（`test_kinematics` の `add_executable` / `target_link_libraries`（`robot_simulator_state_estimation_lib`, `GTest::gtest_main`）/ `add_test` の 3 セット追加）
- Modify: `test/.gitignore`（`!/test_kinematics.cpp` 追記）
- Modify: `AGENTS.md`（test 一覧に `test_kinematics` を追記）

**Interfaces:**
- Consumes: `State` / `Control`（`type.hpp`）
- Produces:
  - `class Kinematics`（抽象・namespace `robot_simulator_state_estimation`）— `virtual State derivative(const State& state, const Control& control) const = 0`、`virtual Eigen::Matrix3d jacobian(const State& state, const Control& control) const = 0`、`virtual ~Kinematics() = default`
  - `class UnicycleKinematics final : public Kinematics` — デフォルトコンストラクタ可能

- [x] **Step 1: 失敗するテストを書く**

`test/test_kinematics.cpp` を新規作成し、`test/CMakeLists.txt` に `test_kinematics` の 3 セットを、`test/.gitignore` に `!/test_kinematics.cpp` を、`include/robot_simulator_state_estimation/.gitignore` に `!/kinematics.hpp` を追記する。`AGENTS.md` の test 一覧にも追記する。最低限次のテストを置く:

```cpp
#include "robot_simulator_state_estimation/kinematics.hpp"
#include "robot_simulator_state_estimation/type.hpp"
#include <cmath>
#include <gtest/gtest.h>
namespace rsse = robot_simulator_state_estimation;
namespace { constexpr double kPi = 3.14159265358979323846; }

// derivative at theta=0: f = (v, 0, w) exactly.
TEST(UnicycleKinematicsTest, DerivativeAtZeroTheta) {
    rsse::UnicycleKinematics k;
    const rsse::State expected{2.0, 0.0, 0.5};  // v=2, w=0.5, theta=0
    EXPECT_TRUE(k.derivative(rsse::State{0.0, 0.0, 0.0}, rsse::Control{2.0, 0.5}).isApprox(expected, 1e-12));
}

// derivative at theta=pi/2: f = (v cos, v sin, w) ~ (0, v, w).
TEST(UnicycleKinematicsTest, DerivativeAtHalfPiTheta) {
    rsse::UnicycleKinematics k;
    const rsse::State expected{0.0, 2.0, 0.5};
    EXPECT_TRUE(k.derivative(rsse::State{0.0, 0.0, kPi / 2}, rsse::Control{2.0, 0.5}).isApprox(expected, 1e-12));
}

// jacobian has only the third column nonzero: J(0,2) = -v sin(theta), J(1,2) = v cos(theta).
TEST(UnicycleKinematicsTest, JacobianAtZeroTheta) {
    rsse::UnicycleKinematics k;
    Eigen::Matrix3d expected = Eigen::Matrix3d::Zero();
    expected(1, 2) = 2.0;  // v cos(0) = 2
    EXPECT_TRUE(k.jacobian(rsse::State{0.0, 0.0, 0.0}, rsse::Control{2.0, 0.5}).isApprox(expected, 1e-12));
}

TEST(UnicycleKinematicsTest, JacobianAtHalfPiTheta) {
    rsse::UnicycleKinematics k;
    Eigen::Matrix3d expected = Eigen::Matrix3d::Zero();
    expected(0, 2) = -2.0;  // -v sin(pi/2) = -2
    EXPECT_TRUE(k.jacobian(rsse::State{0.0, 0.0, kPi / 2}, rsse::Control{2.0, 0.5}).isApprox(expected, 1e-12));
}
```

（実装者は追加ケースを自由にしてよいが、上記の正確な値は変えない。）

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --preset debug && cmake --build --preset debug --parallel --target test_kinematics && ctest --preset debug -R test_kinematics`
Expected: コンパイルエラー（`kinematics.hpp` / `UnicycleKinematics` 未定義）— valid な RED

- [x] **Step 3: `kinematics.hpp` に実装する**

`#include <Eigen/Dense>`・`#include <cmath>`・`type.hpp`。doc comment に「`Kinematics` は連続時間 ODE の単一の真実源。`derivative` は f(x,u)、`jacobian` は ∂f/∂x の解析的ヤコビアン」と書く。`UnicycleKinematics::derivative` は `State{u[0]*cos(s[2]), u[0]*sin(s[2]), u[1]}`、`jacobian` は第 3 列のみ非零（`J(0,2) = -u[0]*sin(s[2])`、`J(1,2) = u[0]*cos(s[2])`、他 0）を返す。

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_kinematics && ctest --preset debug -R test_kinematics`
Expected: PASS

- [x] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/kinematics.hpp \
        include/robot_simulator_state_estimation/.gitignore \
        test/test_kinematics.cpp test/CMakeLists.txt test/.gitignore AGENTS.md
git commit -m "[add] Add Kinematics interface and UnicycleKinematics."
```

### Task 2: `Integrator` インタフェース + `EulerIntegrator`

**Files:**
- Create: `include/robot_simulator_state_estimation/integrator.hpp`
- Modify: `include/robot_simulator_state_estimation/.gitignore`（`!/integrator.hpp` 追記）
- Test: `test/test_integrator.cpp`（新規実行ファイル）
- Modify: `test/CMakeLists.txt`（`test_integrator` の 3 セット追加）
- Modify: `test/.gitignore`（`!/test_integrator.cpp` 追記）
- Modify: `AGENTS.md`（test 一覧に `test_integrator` を追記）

**Interfaces:**
- Consumes: `Kinematics` / `UnicycleKinematics`（Task 1）、`State` / `Control`（`type.hpp`）
- Produces:
  - `class Integrator`（抽象）— `virtual State step(const State& state, const Control& control, double dt) const = 0`、`virtual Eigen::Matrix3d jacobian(const State& state, const Control& control, double dt) const = 0`、`virtual ~Integrator() = default`
  - `class EulerIntegrator final : public Integrator` — `explicit EulerIntegrator(std::unique_ptr<Kinematics> kinematics)`（所有権は move）

- [x] **Step 1: 失敗するテストを書く**

`test/test_integrator.cpp` を新規作成し、`test/CMakeLists.txt` に `test_integrator` の 3 セットを、`test/.gitignore` に `!/test_integrator.cpp` を、`include/robot_simulator_state_estimation/.gitignore` に `!/integrator.hpp` を追記する。`AGENTS.md` にも追記する。最低限次のテストを置く:

```cpp
#include "robot_simulator_state_estimation/integrator.hpp"
#include "robot_simulator_state_estimation/kinematics.hpp"
#include "robot_simulator_state_estimation/type.hpp"
#include <cmath>
#include <memory>
#include <gtest/gtest.h>
namespace rsse = robot_simulator_state_estimation;
namespace { constexpr double kPi = 3.14159265358979323846; }

// Euler step: x + f(x,u)*dt. At theta=0, f=(v,0,w).
TEST(EulerIntegratorTest, StepIsExplicitEuler) {
    rsse::EulerIntegrator e(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::State expected{1.1, 2.0, 0.05};  // {1,2,0} + {1,0,0.5}*0.1
    EXPECT_TRUE(e.step(rsse::State{1.0, 2.0, 0.0}, rsse::Control{1.0, 0.5}, 0.1).isApprox(expected, 1e-12));
}

// Euler jacobian: F = I + (df/dx)*dt. At theta=0, v=1: F(1,2)=v*dt.
TEST(EulerIntegratorTest, JacobianIsIdentityPlusJtimesDt) {
    rsse::EulerIntegrator e(std::make_unique<rsse::UnicycleKinematics>());
    Eigen::Matrix3d expected = Eigen::Matrix3d::Identity();
    expected(1, 2) = 0.1;  // v*cos(0)*dt = 1*0.1
    EXPECT_TRUE(e.jacobian(rsse::State{0.0, 0.0, 0.0}, rsse::Control{1.0, 0.5}, 0.1).isApprox(expected, 1e-12));
}
```

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_integrator && ctest --preset debug -R test_integrator`
Expected: コンパイルエラー（`integrator.hpp` / `EulerIntegrator` 未定義）— valid な RED

- [x] **Step 3: `integrator.hpp` に実装する**

`#include <Eigen/Dense>`・`<memory>`・`kinematics.hpp`・`type.hpp`。`Integrator` 抽象基底を置く。`EulerIntegrator` は `std::unique_ptr<Kinematics> kinematics_` を所有し、`step` は `s + kinematics_->derivative(s, u) * dt`、`jacobian` は `Eigen::Matrix3d::Identity() + kinematics_->jacobian(s, u) * dt` を返す。doc comment に「Euler は任意の Kinematics で動作する汎用 Integrator。ヤコビアンは F = I + (∂f/∂x)·dt」と書く。

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_integrator && ctest --preset debug -R test_integrator`
Expected: PASS

- [x] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/integrator.hpp \
        include/robot_simulator_state_estimation/.gitignore \
        test/test_integrator.cpp test/CMakeLists.txt test/.gitignore AGENTS.md
git commit -m "[add] Add Integrator interface and EulerIntegrator."
```

### Task 3: `ExactIntegrator`（ユニサイクル専用閉形式）

**Files:**
- Modify: `include/robot_simulator_state_estimation/integrator.hpp`（`ExactIntegrator` 追加）
- Test: `test/test_integrator.cpp`（`ExactIntegrator` テスト追加）

**Interfaces:**
- Consumes: `Integrator`（Task 2）、`State` / `Control`（`type.hpp`）
- Produces: `class ExactIntegrator final : public Integrator` — デフォルトコンストラクタ（Kinematics 不要）

- [x] **Step 1: 失敗するテストを書く**

`test/test_integrator.cpp` に次を追加する（Exact の弧公式・sinc・ω→0 極限を固定する）。

```cpp
// Exact with omega=0 must equal pure translation (s=1), matching Euler exactly.
TEST(ExactIntegratorTest, MatchesEulerForZeroOmega) {
    rsse::ExactIntegrator exact;
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::State s{1.0, -2.0, 0.7};
    const rsse::Control u{1.5, 0.0};  // omega = 0
    EXPECT_TRUE(exact.step(s, u, 0.3).isApprox(euler.step(s, u, 0.3), 1e-12));
}

// Exact arc, hand-computed: v=1, omega=pi, dt=1 (half circle, radius 1/pi).
// s = sinc(pi/2) = 2/pi; start (0,0,0) -> (0, 2/pi, pi).
TEST(ExactIntegratorTest, HalfCircleArc) {
    rsse::ExactIntegrator exact;
    const rsse::State expected{0.0, 2.0 / kPi, kPi};
    EXPECT_TRUE(exact.step(rsse::State{0.0, 0.0, 0.0}, rsse::Control{1.0, kPi}, 1.0).isApprox(expected, 1e-12));
}

// Exact jacobian on the half-circle case: F(0,2) = -v dt sin(theta+w dt/2) s = -2/pi.
TEST(ExactIntegratorTest, JacobianHalfCircle) {
    rsse::ExactIntegrator exact;
    Eigen::Matrix3d expected = Eigen::Matrix3d::Identity();
    expected(0, 2) = -2.0 / kPi;  // -1*1*sin(pi/2)*(2/pi)
    EXPECT_TRUE(exact.jacobian(rsse::State{0.0, 0.0, 0.0}, rsse::Control{1.0, kPi}, 1.0).isApprox(expected, 1e-12));
}

// omega exactly 0 must not produce NaN (the sinc 0/0 branch).
TEST(ExactIntegratorTest, ZeroOmegaNoNaN) {
    rsse::ExactIntegrator exact;
    const rsse::State next = exact.step(rsse::State{0.0, 0.0, 0.0}, rsse::Control{1.0, 0.0}, 0.5);
    EXPECT_TRUE(next.allFinite());
    EXPECT_TRUE(exact.jacobian(rsse::State{0.0, 0.0, 0.0}, rsse::Control{1.0, 0.0}, 0.5).allFinite());
}

// Tiny omega: no NaN and agrees with the zero-omega (straight) result.
TEST(ExactIntegratorTest, TinyOmegaStaysFiniteAndMatchesStraight) {
    rsse::ExactIntegrator exact;
    const rsse::State s{0.0, 0.0, 0.0};
    const rsse::State tiny = exact.step(s, rsse::Control{1.0, 1e-12}, 0.01);
    const rsse::State straight = exact.step(s, rsse::Control{1.0, 0.0}, 0.01);
    EXPECT_TRUE(tiny.allFinite());
    EXPECT_TRUE(tiny.isApprox(straight, 1e-9));
}
```

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_integrator && ctest --preset debug -R test_integrator`
Expected: コンパイルエラー（`ExactIntegrator` 未定義）— valid な RED

- [x] **Step 3: `integrator.hpp` に `ExactIntegrator` を実装する**

デフォルトコンストラクタの `final` クラス。内部ヘルパで s = sinc(ωdt/2) を計算する: z = ωdt/2 とし、|z| が十分小さい（例 `|z| < 1e-8`）ときは Taylor `s ≈ 1 − z²/6 + z⁴/120`、それ以外は `s = sin(z)/z`。`step` は Global Constraints の弧公式（x₁, y₁, θ₁）、`jacobian` は同じく F を返す（θ+ωdt/2 と s を使う）。**θ は wrap しない**（doc comment に明記）。Kinematics は使わない（ユニサイクル専用）と doc comment に書く。

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_integrator && ctest --preset debug -R test_integrator`
Expected: PASS

- [x] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/integrator.hpp test/test_integrator.cpp
git commit -m "[add] Add ExactIntegrator with the closed-form unicycle arc."
```

### Task 4: `RK4Integrator`（解析的ヤコビアン・チェーンルール合成）

> **注:** このタスクは Task 5〜7 に必要ない（後続は Euler / Exact のみを使う）。先送りする場合はこのタスクを却下してよい。

**Files:**
- Modify: `include/robot_simulator_state_estimation/integrator.hpp`（`RK4Integrator` 追加）
- Test: `test/test_integrator.cpp`（`RK4Integrator` テスト追加）

**Interfaces:**
- Consumes: `Integrator`（Task 2）、`Kinematics`（Task 1）、`State` / `Control`（`type.hpp`）
- Produces: `class RK4Integrator final : public Integrator` — `explicit RK4Integrator(std::unique_ptr<Kinematics> kinematics)`（所有権は move）

- [x] **Step 1: 失敗するテストを書く**

`test/test_integrator.cpp` に次を追加する。RK4 のヤコビアンは「解析的ヤコビアンを `step` の数値（中心差分）ヤコビアンと照合する」ことで検証する（数値微分はテストの検証専用）。

```cpp
// RK4 with omega=0 reduces to Euler (= Exact): all stages share theta.
TEST(RK4IntegratorTest, MatchesEulerForZeroOmega) {
    rsse::RK4Integrator rk4(std::make_unique<rsse::UnicycleKinematics>());
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::State s{1.0, -2.0, 0.7};
    const rsse::Control u{1.5, 0.0};
    EXPECT_TRUE(rk4.step(s, u, 0.3).isApprox(euler.step(s, u, 0.3), 1e-12));
}

// RK4 is closer to the exact solution than Euler for a turning control.
TEST(RK4IntegratorTest, MoreAccurateThanEuler) {
    rsse::RK4Integrator rk4(std::make_unique<rsse::UnicycleKinematics>());
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    rsse::ExactIntegrator exact;
    const rsse::State s{0.0, 0.0, 0.0};
    const rsse::Control u{1.0, 0.5};
    const double dt = 0.1;
    const double rk4_err = (rk4.step(s, u, dt) - exact.step(s, u, dt)).norm();
    const double euler_err = (euler.step(s, u, dt) - exact.step(s, u, dt)).norm();
    EXPECT_LT(rk4_err, euler_err);
}

// Analytic RK4 jacobian matches the central-difference jacobian of step.
// (Finite differences are used ONLY here, to validate the analytic form.)
TEST(RK4IntegratorTest, JacobianMatchesFiniteDifference) {
    rsse::RK4Integrator rk4(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::State s{0.3, -0.7, 0.9};
    const rsse::Control u{1.2, 0.4};
    const double dt = 0.05;
    const Eigen::Matrix3d analytic = rk4.jacobian(s, u, dt);

    const double h = 1e-6;
    Eigen::Matrix3d numeric = Eigen::Matrix3d::Zero();
    for (int j = 0; j < 3; ++j) {
        rsse::State sp = s, sm = s;
        sp[j] += h; sm[j] -= h;
        numeric.col(j) = (rk4.step(sp, u, dt) - rk4.step(sm, u, dt)) / (2.0 * h);
    }
    EXPECT_TRUE(analytic.isApprox(numeric, 1e-5));
}
```

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_integrator && ctest --preset debug -R test_integrator`
Expected: コンパイルエラー（`RK4Integrator` 未定義）— valid な RED

- [x] **Step 3: `integrator.hpp` に `RK4Integrator` を実装する**

`std::unique_ptr<Kinematics> kinematics_` を所有。`step` は標準 4 ステージ RK4（k1=f(x), k2=f(x+dt/2·k1), k3=f(x+dt/2·k2), k4=f(x+dt·k3), x₁=x+dt/6·(k1+2k2+2k3+k4)）を返す。`jacobian` はチェーンルール合成: A_i = ∂f/∂x をステージ点で評価し、J1=A1、J2=A2·(I+dt/2·J1)、J3=A3·(I+dt/2·J2)、J4=A4·(I+dt·J3)、∂x₁/∂x = I + dt/6·(J1+2J2+2J3+J4) を返す。**θ は wrap しない**（doc comment に明記）。

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_integrator && ctest --preset debug -R test_integrator`
Expected: PASS

- [x] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/integrator.hpp test/test_integrator.cpp
git commit -m "[add] Add RK4Integrator with an analytic chain-rule Jacobian."
```

### Task 5: `Simulator` の Integrator 化（既定 Exact）＋ `angle.hpp` 新設

**Files:**
- Create: `include/robot_simulator_state_estimation/angle.hpp`（`detail::normalize_angle` の移設）
- Modify: `include/robot_simulator_state_estimation/simulator.hpp`
- Modify: `include/robot_simulator_state_estimation/.gitignore`（`!/angle.hpp` 追記）
- Test: `test/test_simulator.cpp`（`SetStateChangesTrajectory` の参照を差し替え・include 更新）

**Interfaces:**
- Consumes: `Integrator` / `ExactIntegrator`（Task 2 / 3）、`detail::normalize_angle`（新規 `angle.hpp`）
- Produces: `angle.hpp` の `detail::normalize_angle`（Task 6 / 7 が利用）。`Simulator` の新しいコンストラクタ（省略時 `ExactIntegrator`）

挙動仕様:
- `Simulator` は `std::unique_ptr<Integrator> integrator_` を所有。コンストラクタ第 3 引数 `std::unique_ptr<Integrator> integrator = std::make_unique<ExactIntegrator>()`（デフォルトが Exact）。
- `step(control)` は `state_ = integrator_->step(state_, control, config_.dt)` の後、`state_[2] = detail::normalize_angle(state_[2])` で wrap（Integrator は wrap しないため）。
- `motion_model_` メンバと `motion_model.hpp` の include を削除。`integrator.hpp` と `angle.hpp` を include。
- **Simulator は move-only になる**（unique_ptr メンバ）。コピー箇所がないことを確認する（`NoisySimulator` は値メンバとして直接初期化、テストは直接構築 — コピー nowhere）。

- [x] **Step 1: 失敗するテストを書く（既存テストの更新）**

`test/test_simulator.cpp` の `SetStateChangesTrajectory` を、`MotionModel` 参照から `ExactIntegrator` 参照へ差し替える:

```cpp
// set_state overwrites the internal state; a subsequent step starts from it.
TEST(SimulatorTest, SetStateChangesTrajectory) {
    rsse::SimulationConfig cfg;  // dt=0.01
    rsse::Simulator sim(cfg);
    const rsse::State target{5.0, -3.0, 1.0};
    sim.set_state(target);
    EXPECT_TRUE(sim.state().isApprox(target, 1e-12));
    // After one step the state follows the Simulator's integrator (default exact).
    sim.step(rsse::Control{1.0, 0.0});
    rsse::ExactIntegrator integrator;
    EXPECT_TRUE(sim.state().isApprox(integrator.step(target, rsse::Control{1.0, 0.0}, cfg.dt), 1e-12));
}
```

include を `motion_model.hpp` → `integrator.hpp` に差し替える。他のテスト（`ThetaWrapsIntoMinusPiPiRange` / `FullTurnReturnsThetaToOriginalValue` など）は変更しない（wrap 不変式の担保としてそのままパスする必要がある）。

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_simulator && ctest --preset debug -R test_simulator`
Expected: コンパイルエラー（`angle.hpp` 未作成・`Simulator` がまだ `MotionModel` 使用）— valid な RED

- [x] **Step 3: `angle.hpp` を新規作成し、`simulator.hpp` を配線し直す**

`angle.hpp`: `motion_model.hpp` から `detail::normalize_angle` をそのまま移設する（`#include <cmath>`・namespace `detail`・doc comment 付き）。`simulator.hpp`: 上記挙動仕様どおり修正する。

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_simulator && ctest --preset debug -R test_simulator`
Expected: PASS（全テスト。wrap テスト含む）

- [x] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/angle.hpp \
        include/robot_simulator_state_estimation/simulator.hpp \
        include/robot_simulator_state_estimation/.gitignore \
        test/test_simulator.cpp
git commit -m "[update] Drive the Simulator with a selectable Integrator (default exact)."
```

### Task 6: `ExtendedKalmanFilter` の Integrator 化（既定 Euler・ヤコビアンを Integrator から）

**Files:**
- Modify: `include/robot_simulator_state_estimation/extended_kalman_filter.hpp`
- Test: `test/test_ekf.cpp`（`PredictMatchesMotionModel` / `TracksConsistentTruth` の書き換え・include 更新）

**Interfaces:**
- Consumes: `Integrator` / `EulerIntegrator` / `UnicycleKinematics`（Task 1 / 2）、`detail::normalize_angle`（Task 5 の `angle.hpp`）
- Produces: `ExtendedKalmanFilter` の新しいコンストラクタ（省略時 `EulerIntegrator`）。手書きヤコビアン F の廃止

挙動仕様:
- `ExtendedKalmanFilter` は `std::unique_ptr<Integrator> integrator_` を所有。コンストラクタ第 5 引数 `std::unique_ptr<Integrator> integrator = std::make_unique<EulerIntegrator>(std::make_unique<UnicycleKinematics>())`（デフォルトが Euler）。
- `predict(control, dt)` の順序（重要）: **(1)** `F = integrator_->jacobian(x_, control, dt)`（予測**前**の推定値で評価）、**(2)** `x_ = integrator_->step(x_, control, dt)`、**(3)** `x_[2] = detail::normalize_angle(x_[2])`（wrap）、**(4)** `P_ = F * P_ * F.transpose() + Q`。Q は従来どおり `diag(q²·dt)`。
- `motion_model_` メンバと手書き F の計算を削除。`motion_model.hpp` の include を `integrator.hpp` と `angle.hpp` に差し替え。
- **EKF は move-only になる**（unique_ptr メンバ）。`create_state_estimator` は既に `unique_ptr<StateEstimator>` を返すためコピーなし。

- [x] **Step 1: 失敗するテストを書く（既存テストの更新）**

`test/test_ekf.cpp` の `PredictMatchesMotionModel` を `EulerIntegrator` 比較へ書き換え、`TracksConsistentTruth` の真値生成を `EulerIntegrator` へ差し替える:

```cpp
// Predict-only (no update): the state follows the EKF's integrator (default
// Euler) exactly when Q = 0.
TEST(ExtendedKalmanFilterTest, PredictMatchesEulerIntegrator) {
    const rsse::State x0{0.0, 0.0, 0.0};
    rsse::ExtendedKalmanFilter ekf(x0, Eigen::Matrix3d::Identity(),
                                   Eigen::Matrix3d::Zero(), Eigen::Matrix2d::Zero());
    rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>());
    const rsse::Control u{1.0, 0.2};
    rsse::State expected = x0;
    for (int k = 0; k < 50; ++k) {
        ekf.predict(u, 0.01);
        expected = euler.step(expected, u, 0.01);
        EXPECT_TRUE(ekf.state().isApprox(expected, 1e-12));
    }
}
```

`TracksConsistentTruth` は `rsse::MotionModel motion; ... motion.predict(...)` を `rsse::EulerIntegrator euler(std::make_unique<rsse::UnicycleKinematics>()); ... euler.step(...)` に差し替える（ω=0 なので数値は不変）。include を `motion_model.hpp` → `integrator.hpp` に差し替え。`CovariancePropagation` は変更しない（F 式は同一・ω=0）。

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_ekf && ctest --preset debug -R test_ekf`
Expected: コンパイルエラー（`ExtendedKalmanFilter` がまだ `MotionModel` 使用・新テストの `EulerIntegrator` 注入不可）— valid な RED

- [x] **Step 3: `extended_kalman_filter.hpp` を配線し直す**

上記挙動仕様どおり修正する。doc comment の「nonlinear MotionModel」記述を「the EKF's Integrator (default Euler)」に更新し、F が Integrator のヤコビアン由来である旨を書く。

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_ekf && ctest --preset debug -R test_ekf`
Expected: PASS（全テスト）

- [x] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/extended_kalman_filter.hpp test/test_ekf.cpp
git commit -m "[update] Drive the EKF with a selectable Integrator and its Jacobian."
```

### Task 7: 移行の完了（`motion_model.hpp` の削除）

**Files:**
- Modify: `include/robot_simulator_state_estimation/linear_kalman_filter.hpp`（include のみ）
- Modify: `include/robot_simulator_state_estimation/noisy_simulator.hpp`（include のみ）
- Modify: `test/test_kf.cpp`（`DivergesFromNonlinearButStaysFinite` の真値を `ExactIntegrator` へ・include 更新）
- Delete: `include/robot_simulator_state_estimation/motion_model.hpp`
- Modify: `include/robot_simulator_state_estimation/.gitignore`（`!/motion_model.hpp` 削除）

**Interfaces:**
- Consumes: `detail::normalize_angle`（Task 5 の `angle.hpp`）、`ExactIntegrator`（Task 3）
- Produces: なし（最終 cleanup）。`motion_model.hpp` は存在しなくなる

挙動仕様:
- `linear_kalman_filter.hpp` / `noisy_simulator.hpp`: `#include ".../motion_model.hpp"` を `#include ".../angle.hpp"` に差し替えるのみ。**実装・挙動は変更しない**（設計決定 3: KF は現状維持）。
- `test_kf.cpp` の `DivergesFromNonlinearButStaysFinite`: 真値生成を `rsse::MotionModel motion; ... motion.predict(...)` から `rsse::ExactIntegrator exact; ... exact.step(...)` へ差し替え（設計決定 6）。include を `motion_model.hpp` → `integrator.hpp` に。緩い不等式（`captured` / `final_gap > gap_when_theta_large` / `final_gap > 1.0` / 共分散有限）はそのまま維持し、パスすることを確認する。
- `motion_model.hpp` を削除し、`include/robot_simulator_state_estimation/.gitignore` から `!/motion_model.hpp` を削除する。

- [x] **Step 1: 失敗するテストを書く（既存テストの更新）**

`test/test_kf.cpp` の `DivergesFromNonlinearButStaysFinite` を上記どおり書き換える。この時点では `motion_model.hpp` はまだ存在するが、テストは新 API を参照する。

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_kf && ctest --preset debug -R test_kf`
Expected: `ExactIntegrator` は既定義のため RED にはならない場合がある。このタスクは「参照の差し替え＋旧ファイル削除」なので、RED の代わりに **Step 3 完了後に全テストがパスすること**を GREEN の基準とする（`motion_model.hpp` 削除後に未更新の参照があればコンパイルエラーで検出される）。

- [x] **Step 3: include を差し替え、`motion_model.hpp` を削除する**

`linear_kalman_filter.hpp` / `noisy_simulator.hpp` の include を差し替え、`motion_model.hpp` を削除し、`.gitignore` の該当行を削除する。`motion_model` / `MotionModel` への残参照がないことを grep で確認する:

```bash
grep -rn "motion_model\|MotionModel" include/ library/ source/ test/ || echo "no references"
```

Expected: `no references`（またはテストファイルのコメントのみ）。

- [x] **Step 4: フルビルドして GREEN を確認する**

Run: `cmake --preset debug && cmake --build --preset debug --parallel && ctest --preset debug`
Expected: 全テスト PASS（警告なし）

- [x] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/linear_kalman_filter.hpp \
        include/robot_simulator_state_estimation/noisy_simulator.hpp \
        include/robot_simulator_state_estimation/motion_model.hpp \
        include/robot_simulator_state_estimation/.gitignore \
        test/test_kf.cpp
git commit -m "[remove] Remove MotionModel after the Kinematics/Integrator migration."
```

（削除は `git rm` または `git add`（削除ステージ）で扱う。`.gitignore` のホワイトリスト記述も同時に削除する。）

## 完了後の確認（手動）

- CLI の回帰: `./build/debug/source/robot_simulator_state_estimation --estimator on --duration 2 --output /tmp/opencode/traj.csv --gps-output /tmp/opencode/gps.csv --estimator-output /tmp/opencode/est.csv` がクラッシュせず CSV を出すこと。ω≠0 の設定では軌道が Euler 基準から O(dt) 乖離する（Exact 化の意図された挙動）。
- `ctest --preset debug` 全体が PASS。