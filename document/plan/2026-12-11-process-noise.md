# プロセスノイズ（真軌道への摂動） 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** 真の軌道をランダム化するプロセスノイズを追加する。`Simulator` は `set_state()` を追加して状態を設定可能にするが、内部は決定論的なまま（ノイズを内包しない）。ノイズは外部コンポーネントが状態遷移後に付与し、摂動後の状態を `set_state()` で書き戻してフィードバック（累積）する。ノイズなし運用も可能。

**Architecture:** 既存 `NoiseModel`（`Observation`・2D 作用）とは**別**の `ProcessNoiseModel` インタフェース（`State`・3D 作用）を新設する。状態は x, y が [m]・θ が [rad] と単位が混在するため、等方ノイズが意味を持たず、成分ごとに σ を持つ。σ は**連続時間の noise spectral density**（1 歩あたりの加算ノイズは σ·√dt）。`NoisySimulator` ラッパが内包する `Simulator` で真状態を 1 歩進め、任意の `ProcessNoiseModel` で摂動し、`set_state()` で書き戻す（**フィードバック**：摂動後の状態が次の歩の起点になる）。GPS 観測は摂動後の状態から取る。設定はトップレベル `process_noise` 節（既定オフ）。

**Tech Stack:** C++20, CMake (preset), Eigen3, nlohmann/json, GoogleTest

**Spec:** なし。設計決定とその意図は本計画の「設計決定と意図」節に記録（決定は 2026-12-11 の会話でユーザー確認済み）。

## Global Constraints

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）
- CMake 3.21 以上。必ず preset（debug / release）を使う。ビルド出力は `build/debug` / `build/release`
- サブモジュール（Eigen3 / nlohmann/json / GoogleTest）は `third_party/` 配下
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）。新規ファイルは必ず該当ディレクトリの `.gitignore` に `!/ファイル名` を追記する
- `Simulator` クラス（`include/robot_simulator_state_estimation/simulator.hpp`）には `set_state(const State&)` を**追加するのみ**。内部の遷移ロジック（`MotionModel::predict` の呼び出し）は変更しない。プロセスノイズは外部コンポーネントとして組み合わせ、`Simulator` 自身にノイズを含めない
- `ProcessNoiseModel` の契約: 実装は状態に対して stateless で、すべてのランダム性は `rng` から得る（`NoiseModel` と同じ規約）
- σ が 0 の成分はノイズを加えず、その成分の randomness を消費しない（`GaussianNoise` の sigma=0 規約を踏襲）
- 新規テスト実行ファイルを作るため、`test/CMakeLists.txt` に `add_executable` / `target_link_libraries` / `add_test` を、`test/.gitignore` に `!/test_<name>.cpp` を追記する。あわせて AGENTS.md の test 一覧（`test/ — テスト（現状 …）`）も更新する

## 設計決定と意図

以下の決定は 2026-12-11 の会話でなされ、ユーザー確認済み。実装者が判断を復元できるよう、却下した選択肢と理由も含めて記録する。

### 1. ノイズは真の軌道側に掛ける（フィルタの Q だけでは不十分）

真状態を `x_{k+1} = f(x_k, u_k) + w_k` のようにランダム化する。決定論的な真軌道＋完全一致モデルだとフィルタが状態をほぼ完全復元してしまい、推定器比較が退化する。プロセスノイズはそれを防ぐベンチマークの土台。フィルタ側の Q は別設定（Doc 2）で、Q = Q_true にできるようにするが、強制はしない。

却下した代替: **フィルタの Q だけを設定する**。真軌道が決定論的なままだと、一致モデルのフィルタが無敵になり、EKF/KF の差もノイズ下での挙動も測れない。

### 2. `ProcessNoiseModel` は `NoiseModel` と統合しない（個別インタフェース）

`NoiseModel` は `Observation`（2D）作用で、両軸とも位置 [m] なので等方ノイズ（軸ごと同一 σ）が意味を持つ。一方プロセスノイズは `State`（3D）作用で、x, y は [m]・θ は [rad] と**単位が混在**する。成分ごとにノイズ規模が異なり得るので等方ノイズは意味を持たず、共分散は対角（または満）行列になる。Lorenz-96 のような同次状態系と違い、本ロボットの状態は異種なので、インタフェースと共分散構造を分離する。（Gaussian サンプル生成のような低レベル ヘルパは共有可能だが、インタフェースは別。）

却下した代替: **`NoiseModel` を 3D に汎化して統合**。観測ノイズ（2D・等方）とプロセスノイズ（3D・異種）の契約が混ざり、`covariance()` の戻り値型や「等方性」の前提が両方で破綻する。

### 3. フィードバック（ランダムウォーク）モデル

摂動後の状態を次の `predict` の入力にする（`x_{k+1} = f(x_k + w_k)` ではなく `x_{k+1} = f(x_k) + w_k` を繰り返す）。これにより真軌道は名目軌道のまわりをランダムウォークし、フィルタは本物の追跡問題に直面する。物理的にも「ロボットの実際の運動が摂動され、それが蓄積する」を表現する。

却下した代替: **出力のみの摂動**（`true_k = deterministic_k + w_k`、フィードバックなし）。各歩の摂動が独立で蓄積せず、運動として非物理的。また `Simulator` をそのまま使えて単純だが、プロセスノイズの標準的な定義でなくベンチマークとしての意味が薄い。

### 4. 統合は `NoisySimulator` ラッパ（内部で `Simulator`を使う）

`Simulator` に `set_state(const State&)` を追加する（遷移ロジックは不変）。`NoisySimulator` は `Simulator` を内包し、`step()` で「`Simulator::step` → プロセスノイズ適用 → `set_state` で書き戻す」を繰り返す。これにより `Simulator` の遷移ロジック（`MotionModel::predict`）を二重実装せずにフィードバック摂動が実現できる。`main.cpp` はプロセスノイズの有無に関わらず `NoisySimulator` を使う（`process_noise` が null のとき `Simulator` と完全一致の挙動）。`Simulator` 単体は決定論的なまま（ノイズを内包しない）。

却下した代替:
- **`main.cpp` のループにインライン**。テスト不能になり、ループが複雑化する。
- **`NoisySimulator` が `MotionModel` を直接使う（旧設計）**。`Simulator` の遷移ロジックと重複する。`set_state` が使えるようになったため不要。

`set_state` の妥当性は 2026-12-11 に再検討し、**維持**と結論づけた。検討した代替:
- **純粋関数化（`step` が次状態を返す / `predict(state, u)` を公開）**: 摂動後の状態を書き戻す経路が依然必要か、状態管理を再実装するかのどちらかになる。純粋な遷移は `MotionModel::predict` ですでに存在するため、`Simulator` に重ねても得るものがない。
- **フック注入（`Simulator` のコンストラクタに post-step コールバック）**: ノイズの挙動が `Simulator` の内部に隠れ、テストが難しくなる。「`Simulator` はノイズを内包しない」原則にも反する。
- **継承（`NoisySimulator` が `Simulator` を継承）**: 継承による再利用は壊れやすい。

採用理由: (1) `NoisySimulator` が `Simulator` と同一の遷移経路を通るため、`step` の変更が自動的に追随する（力学の単一情報源。`MotionModel` 直接利用だと並行する遷移経路の同期が保守負担になる）。(2) 状態セッターの公開はシミュレーションコードでは標準的な継ぎ目であり、カプセル化を安易に破壊するのでもない。(3) API が最小（1 行）で、決定論性も保たれる。なお `set_state` は θ を wrap しない（セッターは可逆であるべき）。[-π, π] の不変式の維持は `NoisySimulator` の責務（挙動仕様・`ThetaStaysWrapped` テストで担保）。

### 5. σ は連続時間の noise spectral density（dt スケールする）

設定する σ は連続時間モデルのノイズ強度（noise spectral density）。1 歩あたりの加算ノイズの標準偏差は σ·√dt（分散は σ²·dt）。これにより dt を変えても単位時間あたりの総ノイズが物理的に不変になる。フィルタ側の Q も同様に spectral density で設定し、Q = diag(q²·dt）として構成する（Doc 2）。q = σ かつ同じ dt なら Q = Q_true になる。

却下した代替: **1 歩あたり σ（dt スケールしない）**。dt を変えたときの総ノイズが意図せず変化し、連続時間モデルとして一貫しない。旧 v1 はこれを採用していたが、2026-12-11 のユーザー指示で spectral density 方式に変更。

### 6. v1 はガウスプロセスノイズのみ（`types` リストなし）

観測ノイズは multiple types の合成（`types`）を持つが、プロセスノイズ v1 はガウスのみ。`enabled` フラグと 3 つの σ のみで構成する。他分布が必要になったらその時に `types` を追加する。

### 挙動仕様（契約）

- `GaussianProcessNoise(sigma_x, sigma_y, sigma_theta)`: 各 σ が負または NaN のとき `std::invalid_argument`（`!(x >= 0.0)` パターン）。σ は連続時間の noise spectral density を表す。
- `apply(state, dt, rng)`: 成分ごとに、σ > 0 なら N(0, σ²·dt)（標準偏差 σ·√dt）を加算。σ = 0 の成分は加算せず randomness も消費しない。消費順序は x → y → θ で固定（再現性のため）。
- `covariance(dt)`: `diag(sigma_x²·dt, sigma_y²·dt, sigma_theta²·dt)` を返す（1 歩あたりの加えるノイズの真の 2 次モーメント）。
- `NoisySimulator::step()`: 内包する `Simulator::step(control)` で決定論的遷移を行い、プロセスノイズがあれば `apply(sim.state(), dt, rng)` で摂動し、θ を `detail::normalize_angle` で [-π, π] に戻して `sim.set_state()` で書き戻す（フィードバック）。プロセスノイズが null のとき `apply` も wrap も `set_state` もせず、`Simulator` と同一の軌道になる。
- `create_process_noise_model(config)`: `config.sigma_*` から `GaussianProcessNoise` を作る。`enabled` はここで参照しない（呼び出し側 main.cpp が判断）。
- 設定検証: 3 つの σ は有限かつ ≥ 0（`validate_experiment_config`）。

## Review Focus

- **θ のラップ**: プロセスノイズで θ が ±π を超えると、次の `step` まで状態の θ が [-π, π] の外になり得る。`NoisySimulator::step` で摂動後に wrap する（設計決定の挙動仕様）。この wrap を行使するテストを Task 3 に追加する。
- **全 σ = 0 のとき randomness を消費しないこと**: 「プロセスノイズ有効だが全 σ=0」は決定論的軌道になるべき。消費すると下流の GPS ノイズ系列とずれる。Task 1・Task 3 のテストで固定する。
- **プロセスノイズ有効・GPS 無効の組み合わせ**: 軌道だけ摂動し、観測は出ない。`main.cpp` の分岐が正しいか（Task 5 の手動検証）。
- 上記以外に、ソフトウェアを使う人にとって噛みつきやすい未テストの失敗モードは確認済み・なし。

## Out of Scope（今回は実装しないこと）

以下は明示的にスコープ外。必要になったら別途計画を書くこと。

1. **ガウス以外のプロセスノイズ分布**（一様、ランダムウォーク速度、Lorenz 風カオス等）: v1 はガウスのみ（設計決定 6）。
2. **状態に v, ω を追加すること**: 状態は `(x, y, θ)` のまま。速度・角速度は既知の制御量なので状態に入れてもベンチマーク価値がない（将来の IMU/エンコーダ課題で再検討）。
3. **プロセスノイズの共分散が非対角（相関）ケース**: 対角 σ のみ。満行列 Q は Doc 2 のフィルタ側で任意に設定可能だが、真側は対角のままとする。
4. **`Simulator` の遷移ロジック変更**: `set_state()` の追加のみ。`step()` の内部（`MotionModel::predict` 呼び出し）は変更しない。
5. **状態推定器そのもの**: `StateEstimator` / EKF / KF は Doc 2・Doc 3。本計画は真軌道をランダム化するまで。
6. **Python ツール（`script/`）の変更**: 摂動は output.csv / gps.csv に現れるだけ。専用の解析は追加しない。

---

### Task 1: `ProcessNoiseModel` インタフェースと `GaussianProcessNoise`・ファクトリ

**Files:**
- Create: `include/robot_simulator_state_estimation/process_noise.hpp`
- Modify: `include/robot_simulator_state_estimation/type.hpp`（`ProcessNoiseConfig` 追加）
- Test: `test/test_process_noise.cpp`（新規実行ファイル）

**Interfaces:**
- Produces:
  - `class ProcessNoiseModel`（抽象）— `virtual State apply(const State& state, double dt, std::mt19937& rng) const = 0;` と `virtual Eigen::Matrix3d covariance(double dt) const = 0;`
  - `class GaussianProcessNoise final : public ProcessNoiseModel` — コンストラクタ `GaussianProcessNoise(double sigma_x, double sigma_y, double sigma_theta)`（σ は spectral density）
  - `struct ProcessNoiseConfig { bool enabled = false; double sigma_x = 0.1; double sigma_y = 0.1; double sigma_theta = 0.1; }`（type.hpp。既定 0.1 は dt=0.01 で 1 歩あたり ~0.01 相当の暫定案）
  - `inline std::unique_ptr<ProcessNoiseModel> create_process_noise_model(const ProcessNoiseConfig& config)`

- [ ] **Step 1: 失敗するテストを書く**

`test/test_process_noise.cpp` を新規作成する。既存 `test_noise_model.cpp` と同じスタイル（`namespace rsse = robot_simulator_state_estimation;`、`kSeed` 定数、`kTol`）。最低限次のテストを置く:

```cpp
// Zero sigmas leave the state unchanged and draw no randomness.
TEST(GaussianProcessNoiseTest, ZeroSigmasAreNoOp) {
    rsse::GaussianProcessNoise noise(0.0, 0.0, 0.0);
    std::mt19937 rng_a(kSeed);
    std::mt19937 rng_b(kSeed);
    const rsse::State state{1.0, -2.0, 0.5};

    const rsse::State out = noise.apply(state, kDt, rng_a);
    EXPECT_TRUE(rsse::State(out).isApprox(state, kTol));
    // No randomness consumed: rng_a still matches a fresh rng_b.
    std::normal_distribution<double> dist_a(0.0, 1.0);
    std::normal_distribution<double> dist_b(0.0, 1.0);
    EXPECT_DOUBLE_EQ(dist_a(rng_a), dist_b(rng_b));
}

// Covariance is diag(sigma_x^2*dt, sigma_y^2*dt, sigma_theta^2*dt).
TEST(GaussianProcessNoiseTest, CovarianceIsDiagonalSigmaSquaredTimesDt) {
    rsse::GaussianProcessNoise noise(0.1, 0.2, 0.3);
    const double dt = kDt;  // e.g. 0.01
    const Eigen::Matrix3d expected =
        (Eigen::Vector3d() << 0.01*dt, 0.04*dt, 0.09*dt).finished().asDiagonal();
    EXPECT_TRUE(noise.covariance(dt).isApprox(expected, kTol));
}

// Same seed reproduces; different seeds differ.
TEST(GaussianProcessNoiseTest, SameSeedReproduces) { /* ... */ }
TEST(GaussianProcessNoiseTest, PerComponentStdMatches) { /* N=100000 で各成分の分散 ≈ σ²·dt、相対許容差 0.05 */ }

// Negative / NaN sigma throws std::invalid_argument (per component).
TEST(GaussianProcessNoiseTest, InvalidSigmaThrows) { /* -0.1 と NaN で throw */ }

// Factory builds a GaussianProcessNoise from the config.
TEST(ProcessNoiseFactoryTest, CreatesGaussianModel) {
    rsse::ProcessNoiseConfig config;  // enabled は参照されない
    const auto model = rsse::create_process_noise_model(config);
    ASSERT_NE(model, nullptr);
    const double dt = kDt;
    EXPECT_TRUE(model->covariance(dt).isApprox(
        (Eigen::Vector3d() << 0.1*0.1*dt, 0.1*0.1*dt, 0.1*0.1*dt).finished().asDiagonal(), kTol));
}
```

`kDt` はテスト内の定数（例 `constexpr double kDt = 0.01;`）。`SameSeedReproduces` / `PerComponentStdMatches` は既存ノイズテストの同名テストを 3D に拡張した形にする。

- [ ] **Step 2: ビルドして RED を確認する**

`test/CMakeLists.txt` に `test_process_noise` の `add_executable` / `target_link_libraries`（`robot_simulator_state_estimation_lib`, `GTest::gtest_main`）/ `add_test` を追加し、`test/.gitignore` に `!/test_process_noise.cpp` を追記する。

Run: `cmake --preset debug && cmake --build --preset debug --parallel --target test_process_noise && ctest --preset debug -R test_process_noise`
Expected: コンパイルエラー（`process_noise.hpp` / `GaussianProcessNoise` 未定義）— valid な RED

- [ ] **Step 3: 実装する**

`type.hpp` の `NoiseConfig` の直後に `ProcessNoiseConfig` を追加する（コメントも既存の書式に合わせる）。`sigma_*` の既定 0.01 は暫定案。

`process_noise.hpp` を新規作成する。`noise_model.hpp` と同じ include・namespace・doc comment スタイル。`ProcessNoiseModel`（純virtual、`~ProcessNoiseModel() = default`）、`GaussianProcessNoise`（コンストラクタで `!(x >= 0.0)` 検証、`apply(state, dt, rng)` は σ>0 の成分だけ `std::normal_distribution<double> dist(0.0, sigma * std::sqrt(dt))` を作って加算・順序 x→y→θ、`covariance(dt)` は対角行列 `diag(σ²·dt)`）、`create_process_noise_model`（`GaussianProcessNoise` を返す inline 関数）を置く。`#include "robot_simulator_state_estimation/type.hpp"` と `<Eigen/Dense>`, `<memory>`, `<random>`, `<stdexcept>`, `<cmath>`。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_process_noise && ctest --preset debug -R test_process_noise`
Expected: PASS

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/process_noise.hpp \
        include/robot_simulator_state_estimation/type.hpp \
        include/robot_simulator_state_estimation/.gitignore \
        test/test_process_noise.cpp test/CMakeLists.txt test/.gitignore
git commit -m "[add] Add ProcessNoiseModel interface and Gaussian process noise."
```

### Task 2: `Simulator` に `set_state()` を追加

**Files:**
- Modify: `include/robot_simulator_state_estimation/simulator.hpp`（`set_state` 追加）
- Test: `test/test_simulator.cpp`（拡張）

**Interfaces:**
- Produces: `Simulator::set_state(const State&)` — 内部状態を書き換える。遷移ロジック（`step` → `MotionModel::predict`）は変更しない。

`Simulator` は決定論的なまま。ノイズを内部に持たせず、外部から摂動後の状態を書き込めるようにするのが目的の変更。これにより `NoisySimulator`（Task 3）がフィードバック摂動を実現できる。

- [ ] **Step 1: 失敗するテストを書く**

`test/test_simulator.cpp` に追加する:

```cpp
// set_state overwrites the internal state; a subsequent step starts from it.
TEST(SimulatorTest, SetStateChangesTrajectory) {
    rsse::SimulationConfig cfg;  // dt=0.01
    rsse::Simulator sim(cfg);
    const rsse::State target{5.0, -3.0, 1.0};
    sim.set_state(target);
    EXPECT_TRUE(sim.state().isApprox(target, 1e-12));
    // 1 歩進めると target から MotionModel 遷移する
    sim.step(rsse::Control{1.0, 0.0});
    rsse::MotionModel motion;
    EXPECT_TRUE(sim.state().isApprox(motion.predict(target, rsse::Control{1.0, 0.0}, cfg.dt), 1e-12));
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --preset debug && cmake --build --preset debug --parallel --target test_simulator && ctest --preset debug -R test_simulator`
Expected: コンパイルエラー（`set_state` 未定義）— valid な RED

- [ ] **Step 3: 実装する**

`simulator.hpp` の `state()` の直後に `void set_state(const State& state) { state_ = state; }` を追加する。doc comment に「内部状態を外部から設定する（プロセスノイズのフィードバック書き戻し用）」と書く。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_simulator && ctest --preset debug -R test_simulator`
Expected: PASS

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/simulator.hpp test/test_simulator.cpp
git commit -m "[add] Add set_state to Simulator for external feedback."
```

### Task 3: `NoisySimulator` ラッパ（内部で `Simulator`を使う）

**Files:**
- Create: `include/robot_simulator_state_estimation/noisy_simulator.hpp`
- Test: `test/test_noisy_simulator.cpp`（新規実行ファイル）

**Interfaces:**
- Consumes: `ProcessNoiseModel` / `GaussianProcessNoise`（Task 1）、`Simulator`（Task 2 の `set_state` 付き）、`detail::normalize_angle`（既存 `motion_model.hpp`）
- Produces: `class NoisySimulator` — コンストラクタ `NoisySimulator(const SimulationConfig& config, const State& initial_state, std::unique_ptr<ProcessNoiseModel> process_noise, std::mt19937& rng)`、`void step(const Control& control)`、`State state() const`

- [ ] **Step 1: 失敗するテストを書く**

`test/test_noisy_simulator.cpp` を新規作成する。`test/CMakeLists.txt` と `test/.gitignore` を Task 1 と同じ要領で拡張する。

```cpp
// With a null process noise model, NoisySimulator matches Simulator exactly.
TEST(NoisySimulatorTest, NullNoiseMatchesSimulator) {
    const rsse::SimulationConfig sim_cfg;  // dt=0.01, duration=10, seed=42
    rsse::Simulator ref(sim_cfg);
    rsse::NoisySimulator noisy(sim_cfg, rsse::State::Zero(), nullptr, *new std::mt19937(42));
    const rsse::Control u{1.0, 0.2};
    for (int k = 0; k < 100; ++k) {
        ref.step(u);
        noisy.step(u);
        EXPECT_TRUE(noisy.state().isApprox(ref.state(), 1e-12));
    }
}

// Process noise perturbs the state and feeds back: two runs with the same
// seed agree, and the trajectory drifts away from the deterministic one.
TEST(NoisySimulatorTest, NoiseIsReproducibleAndPerturbs) { /* 同一シードで一致、決定論的軌道と異なる */ }

// Theta stays wrapped into [-pi, pi] even when process noise pushes it past.
TEST(NoisySimulatorTest, ThetaStaysWrapped) {
    // 大きな sigma_theta で多数ステップし、state()[2] が常に [-pi, pi] に収まることを確認
}

// All-zero sigmas: randomness is not consumed, trajectory stays deterministic.
TEST(NoisySimulatorTest, ZeroSigmasStayDeterministic) { /* ... */ }
```

`NullNoiseMatchesSimulator` の `new std::mt19937` はリークするがテスト内限りの簡潔さとして許容（`unique_ptr` で包んでもよい）。

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_noisy_simulator && ctest --preset debug -R test_noisy_simulator`
Expected: コンパイルエラー（`NoisySimulator` 未定義）— valid な RED

- [ ] **Step 3: 実装する**

`noisy_simulator.hpp` を新規作成する。メンバは `Simulator simulator_`、`double dt_`、`std::unique_ptr<ProcessNoiseModel> process_noise_`（null 可）、`std::mt19937* rng_`（非所有・呼び出し側が生存保証）。`step()` は設計決定の挙動仕書の通り:

```cpp
void step(const Control& control) {
    simulator_.step(control);  // 決定論的遷移
    if (process_noise_) {
        State perturbed = process_noise_->apply(simulator_.state(), dt_, *rng_);
        perturbed[2] = detail::normalize_angle(perturbed[2]);
        simulator_.set_state(perturbed);  // フィードバック書き戻し
    }
}
State state() const { return simulator_.state(); }
```

`simulator.hpp` と `motion_model.hpp` を include する（`detail::normalize_angle` のため）。コンストラクタは `simulator_(config, initial_state)`、`dt_(config.dt)` で初期化。doc comment に「`process_noise` は null 可（無効）」「`rng` は非所有、このオブジェクトより長生きすること」を書く。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_noisy_simulator && ctest --preset debug -R test_noisy_simulator`
Expected: PASS

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/noisy_simulator.hpp \
        include/robot_simulator_state_estimation/.gitignore \
        test/test_noisy_simulator.cpp test/CMakeLists.txt test/.gitignore
git commit -m "[add] Add NoisySimulator wrapper with feedback process noise."
```

### Task 4: 設定スキーマ（parse / validate / ドキュメント）

**Files:**
- Modify: `include/robot_simulator_state_estimation/config.hpp`（`ExperimentConfig` に `process_noise`、スキーマコメント）
- Modify: `library/config.cpp`（`parse_process_noise`、`validate_experiment_config`）
- Test: `test/test_config.cpp`（拡張）

**Interfaces:**
- Consumes: `ProcessNoiseConfig`（Task 1）
- Produces: JSON キー `process_noise.{enabled,sigma_x,sigma_y,sigma_theta}` の受理、`ExperimentConfig::process_noise`

- [ ] **Step 1: 失敗するテストを書く**

`test/test_config.cpp` に追加する:

```cpp
// Process noise defaults to disabled with the documented sigma defaults.
TEST(ExperimentConfigTest, ProcessNoiseDefaults) {
    rsse::ExperimentConfig config;
    EXPECT_FALSE(config.process_noise.enabled);
    EXPECT_DOUBLE_EQ(config.process_noise.sigma_x, 0.1);
    EXPECT_DOUBLE_EQ(config.process_noise.sigma_theta, 0.1);
}

// The process_noise section is parsed.
TEST(ExperimentConfigTest, ProcessNoiseConfiguration) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
                    R"({"process_noise": {"enabled": true, "sigma_x": 0.02,
                       "sigma_y": 0.03, "sigma_theta": 0.05}})",
                    config, error))
        << error;
    EXPECT_TRUE(config.process_noise.enabled);
    EXPECT_DOUBLE_EQ(config.process_noise.sigma_x, 0.02);
    EXPECT_DOUBLE_EQ(config.process_noise.sigma_y, 0.03);
    EXPECT_DOUBLE_EQ(config.process_noise.sigma_theta, 0.05);
}

// Unknown keys inside process_noise are rejected.
TEST(ExperimentConfigTest, ProcessNoiseUnknownKeyRejected) { /* "sigma_z" は拒否 */ }

// Validation: sigmas must be finite and >= 0.
TEST(ExperimentConfigTest, ProcessNoiseValidation) {
    // sigma_x = -0.1 / NaN は validate_experiment_config が拒否、0.0 は受理
}
```

既存の「未知トップレベルキー拒否」テストに `"process_noise"` が受理されるケースと、typo（`"process_noisee"`）が拒否されるケースを 1 行ずつ追加する。

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_config && ctest --preset debug -R test_config`
Expected: FAIL（`process_noise` は未知トップレベルキーとして拒否される）

- [ ] **Step 3: 実装する**

`config.hpp`: `ExperimentConfig` に `ProcessNoiseConfig process_noise;` を追加（`sensors` の前でも後でもよいが、コメントの書式を合わせる）。スキーマコメントのトップレベルに `"process_noise": { "enabled": false, "sigma_x": 0.1, "sigma_y": 0.1, "sigma_theta": 0.1 }` を追記し、`allowed_top` の説明にも触れる。σ は連続時間の noise spectral density である旨をコメントに明記する。

`library/config.cpp`:
- `parse_process_noise(const json&, ProcessNoiseConfig&, std::string&)` を追加（`require_object` → `reject_unknown_keys`（allowed: `enabled`, `sigma_x`, `sigma_y`, `sigma_theta`）→ `read_optional_bool` / `read_optional_number`）。`parse_noise` と同じスタイル。
- `parse_experiment_config_json` の `allowed_top` に `"process_noise"` を追加し、`document.find("process_noise")` で `parse_process_noise` を呼ぶ（`parsed` に対して）。
- `validate_experiment_config` に 3 つの σ の有限性・非負チェックを追加（エラーメッセージは `"process_noise.sigma_x must be a non-negative finite number"` の形、既存 GPS ノイズチェックと同じ文型）。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_config && ctest --preset debug -R test_config`
Expected: PASS

- [ ] **Step 5: コミットする**

```bash
git add library/config.cpp include/robot_simulator_state_estimation/config.hpp test/test_config.cpp
git commit -m "[add] Add process_noise keys to experiment config schema."
```

### Task 5: CLI フラグと `main.cpp` 統合

**Files:**
- Modify: `source/main.cpp`

**Interfaces:**
- Consumes: `NoisySimulator`（Task 3）、`create_process_noise_model`（Task 1）、`ExperimentConfig::process_noise`（Task 4）
- Produces: CLI フラグ `--process-noise <on|off>` / `--process-noise-sigma-x` / `--process-noise-sigma-y` / `--process-noise-sigma-theta`、摂動後の軌道・観測

CLI に自動テストはない（main.cpp のテスト実行ファイルなし）ため、手動検証する。

- [ ] **Step 1: 実装する**

既存のパターンに合わせる:
- `std::optional<bool> opt_process_noise_enabled;` と `std::optional<double> opt_process_noise_sigma_x / _y / _theta;` を宣言。
- 引数解析分岐で `--process-noise` は `require_on_off`、σ 3 つは `require_value`。
- マージ節（GPS 出力のマージの後、`check_noise_param_consistency` のブロックより前）で `config.process_noise` に反映。
- `print_usage` に 4 フラグの行を追加。
- 本体: `rsse::Simulator simulator(...)` の代わりに `NoisySimulator` を作る。プロセスノイズは `config.process_noise.enabled` のときだけ `create_process_noise_model(config.process_noise)`、さもなくば `nullptr`。RNG は `std::mt19937 process_rng(config.simulation.seed);`（GPS の `gps_rng` とは別のインスタンス）。
- ループは `noisy_sim.step(config.control);` の後に `noisy_sim.state()` を軌道・観測に使う。`record_observation` は `gps_sensor.observe(noisy_sim.state())` を見る形に変更（`simulator.state()` 参照を置き換え）。`t=0` の初期軌道点は `noisy_sim.state()`（初期状態・摂動前）。
- サマリ行は従来どおり（軌道点数・GPS 観測数）。

- [ ] **Step 2: ビルドする**

Run: `cmake --build --preset debug --parallel`
Expected: 成功

- [ ] **Step 3: 手動検証する**

```bash
# 既定（プロセスノイズオフ）は従来の出力と一致すること（回帰確認）
./build/debug/robot_simulator_state_estimation --duration 1 --out none --gps-out none
# プロセスノイズオン: output.csv の軌道が決定論的な円弧からずれること
./build/debug/robot_simulator_state_estimation \
    --process-noise on --process-noise-sigma-x 0.05 --process-noise-sigma-theta 0.05 \
    --duration 5 --output /tmp/opencode/pn.csv --gps-out none
# 範囲外の σ は検証で拒否され、終了コード 1 になること
./build/debug/robot_simulator_state_estimation --process-noise-sigma-x -1 --out none
# プロセスノイズ有効・GPS 無効の組み合わせが動くこと
./build/debug/robot_simulator_state_estimation --process-noise on --gps off --duration 2 --out none
```

- [ ] **Step 4: コミットする**

```bash
git add source/main.cpp
git commit -m "[add] Wire process noise into the simulation loop with CLI flags."
```