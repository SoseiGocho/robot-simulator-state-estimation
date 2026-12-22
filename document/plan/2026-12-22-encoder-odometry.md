# ホイールオドメトリ融合（予測入力）実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。
>
> **前提:** 本計画は Plan A `2026-12-22-encoder-sensor.md`（エンコーダ・センサーシミュレーション）が完了していることを前提とする。`EncoderSensor`・`RobotConfig`・`EncoderSensorConfig`・runner へのエンコーダ記録（`encoder_observations`）が既にある。本計画はそれらのチック観測を**推定器の予測入力**として使う。

**Goal:** エンコーダ・チック増分 `(ΔC_L, ΔC_R)` を車体オドメトリ速度 `(v, ω)` に変換し、状態推定器の `predict` の制御入力として使う（ZOH で毎 dt、初速は `(0,0)`）。GPS は従来どおり `update` に残す。GPS を無効にすると純オドメトリ・デッドレコニングになる。状態は `(x, y, θ)` のまま（速度拡張なし）。量子化誤差はオドメトリ・ヤコビアンとインテグレータの制御ヤコビアン経由で予測共分散 `Q` に反映する。

**Architecture:** 新規 `Odometry` クラス（header-only、stateless）がチック → `(v, ω)` 変換と、量子化から導く速度共分散 `Σ_v` を提供する。`Kinematics` / `Integrator` に制御ヤコビアン `∂step/∂u` を追加し、`KalmanFilter::predict` で `Q += G·Σ_u·Gᵀ`（`G` は制御ヤコビアン、`Σ_u` は ZOH 保持バイアス補正 `(T/dt)·Σ_v`）を足す。`ExperimentRunner` はエンコーダ有効時にオドメトリ速度を ZOH で保持し、予測制御を `config_.control` から差し替える。GPS は `update` のまま。設定キー・CLI フラグは新設しない（オドメトリ融合は `estimator && encoders` が同時に有効な時に自動で有効化）。

**Tech Stack:** C++20, CMake (preset), Eigen3, nlohmann/json, GoogleTest

**Spec:** `document/architecture_decision_record/2026-12-22-encoder-odometry.md`（オドメトリを予測入力とする決定・5 状態拡張の却下・ZOH タイミング・初期速度 `(0,0)`・GPS update 維持・量子化 → Q の方針を含む）

## Global Constraints

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）
- CMake 3.21 以上。必ず preset（debug / release）を使う。ビルド出力は `build/debug` / `build/release`
- テストは GoogleTest。実行ファイル 1 つにつき `add_test` 1 件。`GTest::gtest_main` をリンク
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）。新規ファイルは所有ディレクトリの `.gitignore` に `!/ファイル名` を追記する
- コミット形式 `[add]` / `[fix]` / `[update]` / `[remove]` + 英文（動詞原形・末尾ピリオド）
- `Observation` は `Eigen::Vector2d` 固定。チック `(ΔC_L, ΔC_R)` は 2D に収まるが単位は count（GPS のメートルと異なる）。`Control` も `Eigen::Vector2d`（`(v, ω)`）
- **設定キー・CLI フラグを新設しない**。オドメトリ融合は `estimator.enabled && sensors.encoders.enabled` の両方が真の時に自動で有効化される。`Σ_u` は `robot` パラメータ・エンコーダ周期・`simulation.dt` から導出する
- 推定器は既定 OFF のため、既定の run は影響を受けない（既存テストの回帰を Task 4 で確認）
- エンコーダ・チックは `update` に**絶対**流さない（観測空間が不一致でフィルタが壊れる。Plan A の Review Focus が引き続き有効）

## Review Focus

- **後方互換:** `KalmanFilter` の `control_covariance` 既定値は `Zero`。`Σ_u = 0` のとき `Q` は従来とビット単位で同一（Task 3 の回帰テストが所有）
- **制御ヤコビアンの正確性:** `G` を誤ると `Q` が静かに壊れる（予測共分散が過小/過大評価されフィルタが暴走）。数値中心差分による検証テストが所有（Task 2）
- **ZOH タイミング:** 初期速度は `(0,0)`（最初の predict は `(0,0)` を使う）。`to_velocity` は名目周期 `T` ではなく**実際の経過時間** `elapsed` を使う（Task 1 / Task 4）
- **`Σ_u` スケール `(T/dt)`:** ZOH 保持バイアスの扱い。この係数を抜くと `Q` が `dt/T` 倍過小評価される（Task 4 の導出コメントが所有）
- **チックは update へ漏らさない:** Plan A の Review Focus が引き続き有効。本計画でもエンコーダは予測入力専用
- **既存テストの回帰:** 推定器有効の既存テスト（`EstimatorTracksTruth`・`ReproducibleWithSameSeed`・`GpsDisabledEstimatorOn`・`PartialRWarningSurfaced` など）は全て green のまま（Task 4 の full `ctest` で確認）

## File Structure

| ファイル | 責務 | 操作 |
|---|---|---|
| `include/robot_simulator_state_estimation/odometry.hpp` | `Odometry`（チック → `(v,ω)`・速度共分散、header-only・stateless） | 新規 |
| `include/robot_simulator_state_estimation/kinematics.hpp` | `Kinematics::control_jacobian`（∂f/∂u）追加 | 変更 |
| `include/robot_simulator_state_estimation/integrator.hpp` | `Integrator::control_jacobian`（∂step/∂u）追加（3 実装） | 変更 |
| `include/robot_simulator_state_estimation/kalman_filter.hpp` | `control_covariance` メンバ・`predict` の `Q += G·Σ_u·Gᵀ` | 変更 |
| `include/robot_simulator_state_estimation/state_estimator_factory.hpp` | `create_state_estimator` の第 4 引数 `control_covariance` 追加 | 変更 |
| `include/robot_simulator_state_estimation/experiment_runner.hpp` | オドメトリ ZOH・予測制御の差し替え・純オドメトリモード・警告 | 変更 |
| `include/robot_simulator_state_estimation/config.hpp` | estimator スキーマ・コメント更新（`Q` に `G·Σ_u·Gᵀ` を加える旨） | 変更 |
| `test/test_odometry.cpp` | オドメトリ変換・共分散の単体テスト | 新規 |
| `test/test_kinematics.cpp` / `test/test_integrator.cpp` | 制御ヤコビアンの閉形式・数値検証テスト | 変更 |
| `test/test_kalman_filter.cpp` | `control_covariance` の手計算テスト・回帰 | 変更 |
| `test/test_experiment_runner.cpp` | 初期速度 `(0,0)`・純オドメトリ・警告テスト | 変更 |
| `test/CMakeLists.txt` / `test/.gitignore` / `include/robot_simulator_state_estimation/.gitignore` | 新規ファイルの登録 | 変更 |

**スコープ外（別途）:** `script/run_experiment.py` への反映、加算ノイズ・すべりモデル（Plan A で保留）、IMU、速度拡張フィルタ（ADR で却下）。

---

### Task 1: Odometry クラス（チック → 車体速度変換）

**Files:**
- Create: `include/robot_simulator_state_estimation/odometry.hpp`
- Create: `test/test_odometry.cpp`
- Modify: `test/CMakeLists.txt`（`add_executable` / `target_link_libraries` / `add_test` を既存エントリ同形式で追加）
- Modify: `test/.gitignore`（`!/test_odometry.cpp`）
- Modify: `include/robot_simulator_state_estimation/.gitignore`（`!/odometry.hpp`）

**Interfaces:**
- Consumes: `RobotConfig`（Plan A）、`Observation` / `Control`（`type.hpp`）
- Produces: `class Odometry`、`explicit Odometry(const RobotConfig& robot, double period)`、`Control to_velocity(const Observation& ticks, double elapsed) const`、`Eigen::Matrix2d velocity_covariance() const`（Task 4 が使用）

変換の方針（Plan A の順変換の厳密逆変換、丸めを除く）。`k = 2πr / N` [m/count]（1 チックあたりの車輪変位）:
1. `Δs_R = ΔC_R · k`、`Δs_L = ΔC_L · k`（左右車輪の弧長変位 [m]）
2. `Δs = (Δs_R + Δs_L) / 2`（車体中心の弧長）、`Δθ = (Δs_R − Δs_L) / b`（向きの変化、`b` は `track_width`）
3. 戻り値 `Control(Δs / elapsed, Δθ / elapsed)`（平均線速度 `v` [m/s]・平均角速度 `ω` [rad/s]）

速度共分散（量子化 ±0.5 count → 一様分布、分散 `1/12` count²）。名目周期 `T`（ctor の `period`）から ctor 時に事前計算:
- `a = k / (2T)`（`Δs/2` を `T` で割って `v` になる係数）、`c = k / (bT)`（`Δθ` を `bT` で割って `ω` になる係数）
- チック誤差共分散 `Σ_tick = (1/12)·I`（2×2）。ヤコビアン `J = [[a, a], [−c, c]]`（`v` 行は両車輪に `+a`、`ω` 行は `+c`/`−c`）
- `Σ_v = J · Σ_tick · Jᵀ = diag(a²/6, c²/6)`（対角。左右の量子化誤差が独立一様のため）

既定値 `r=0.05, b=0.30, N=500` → `k = 2π·0.05/500 ≈ 0.00062832` m/count。`T=0.02` → `a ≈ 0.015708`、`c ≈ 0.052360`、`σ_v ≈ 0.006415` m/s、`σ_ω ≈ 0.021392` rad/s。

- [ ] **Step 1: 失敗するテストを書く**

`test/test_gps_sensor.cpp` / `test/test_encoder_sensor.cpp` と同じスタイル（`namespace rsse = robot_simulator_state_estimation;`、コメント付き TEST）で `test/test_odometry.cpp` を作成。既定と同じ `RobotConfig{0.05, 0.30, 500}`・`period = 0.02` を使う:

```cpp
// Straight ticks (both wheels equal): pure forward velocity, zero angular velocity.
// 32 counts * k = 32 * 0.00062832 = 0.02010 m over 0.02 s -> v = 1.00531 m/s.
TEST(OdometryTest, StraightTicksGiveForwardVelocity) {
    rsse::Odometry odom(rsse::RobotConfig{0.05, 0.30, 500}, 0.02);
    const rsse::Control u = odom.to_velocity(rsse::Observation{32.0, 32.0}, 0.02);
    EXPECT_NEAR(u[0], 1.00531, 1e-4);
    EXPECT_DOUBLE_EQ(u[1], 0.0);
}

// Pure rotation (left backward, right forward): zero velocity, nonzero omega.
// delta_s_R - delta_s_L = 2k, delta_theta = 2k/b, omega = 2k/(b*elapsed).
TEST(OdometryTest, RotationTicksGiveAngularVelocity) {
    rsse::Odometry odom(rsse::RobotConfig{0.05, 0.30, 500}, 0.02);
    const rsse::Control u = odom.to_velocity(rsse::Observation{-1.0, 1.0}, 0.02);
    EXPECT_DOUBLE_EQ(u[0], 0.0);
    EXPECT_NEAR(u[1], 2.0 * 0.00062832 / (0.30 * 0.02), 1e-5);
}

// Velocities scale inversely with elapsed time (same ticks over a longer interval).
TEST(OdometryTest, VelocityScalesWithElapsed) {
    rsse::Odometry odom(rsse::RobotConfig{0.05, 0.30, 500}, 0.02);
    const rsse::Control fast = odom.to_velocity(rsse::Observation{32.0, 32.0}, 0.02);
    const rsse::Control slow = odom.to_velocity(rsse::Observation{32.0, 32.0}, 0.04);
    EXPECT_DOUBLE_EQ(slow[0], fast[0] / 2.0);
    EXPECT_DOUBLE_EQ(slow[1], fast[1] / 2.0);
}

// Velocity covariance matches the hand-computed diag(a^2/6, c^2/6).
TEST(OdometryTest, VelocityCovarianceMatchesHandComputation) {
    rsse::Odometry odom(rsse::RobotConfig{0.05, 0.30, 500}, 0.02);
    const double k = 2.0 * M_PI * 0.05 / 500.0;
    const double a = k / (2.0 * 0.02);
    const double c = k / (0.30 * 0.02);
    const Eigen::Matrix2d sigma_v = odom.velocity_covariance();
    EXPECT_NEAR(sigma_v(0, 0), a * a / 6.0, 1e-12);
    EXPECT_NEAR(sigma_v(1, 1), c * c / 6.0, 1e-12);
    EXPECT_DOUBLE_EQ(sigma_v(0, 1), 0.0);
    EXPECT_DOUBLE_EQ(sigma_v(1, 0), 0.0);
}

// Non-positive period or elapsed throws.
TEST(OdometryTest, ThrowsOnNonPositivePeriodOrElapsed) {
    EXPECT_THROW(rsse::Odometry(rsse::RobotConfig{0.05, 0.30, 500}, 0.0), std::invalid_argument);
    rsse::Odometry odom(rsse::RobotConfig{0.05, 0.30, 500}, 0.02);
    EXPECT_THROW(odom.to_velocity(rsse::Observation{1.0, 1.0}, 0.0), std::invalid_argument);
    EXPECT_THROW(odom.to_velocity(rsse::Observation{1.0, 1.0}, -1.0), std::invalid_argument);
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --preset debug && cmake --build --preset debug --parallel --target test_odometry && ctest --preset debug -R test_odometry`
Expected: `odometry.hpp` 未作成のためコンパイルエラー（valid な RED）

- [ ] **Step 3: `include/robot_simulator_state_estimation/odometry.hpp` を実装する**

`gps_sensor.hpp` と同じ header-only 構造。クラスコメントに「エンコーダ・チック増分を車体速度 `(v, ω)` に変換する（Plan A の順変換の逆変換、丸めを除く）。stateless。速度共分散は量子化 ±0.5 count（一様・分散 1/12）から名目周期 `T` で事前計算。`Q` への反映は名目周期近似（ADR 2026-12-22-encoder-odometry）。`to_velocity` は実際の経過時間を使う」と書く。ctor は `period ≤ 0` で `std::invalid_argument`、`k = 2πr/N`・`Σ_v = diag(a²/6, c²/6)` を member に保持。`to_velocity` は `elapsed ≤ 0` で `std::invalid_argument`、上記 1〜3 を返す。`M_PI` は `<cmath>`（既存コードの慣習に従う。無ければ `std::numbers::pi_v<double>`・`<numbers>`）。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_odometry && ctest --preset debug -R test_odometry`
Expected: PASS（5 テスト）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/odometry.hpp \
        include/robot_simulator_state_estimation/.gitignore \
        test/test_odometry.cpp test/CMakeLists.txt test/.gitignore
git commit -m "[add] Add Odometry converter from wheel ticks to body velocity."
```

### Task 2: Kinematics / Integrator の制御ヤコビアン

**Files:**
- Modify: `include/robot_simulator_state_estimation/kinematics.hpp`
- Modify: `include/robot_simulator_state_estimation/integrator.hpp`
- Test: `test/test_kinematics.cpp`
- Test: `test/test_integrator.cpp`

**Interfaces:**
- Consumes: 既存 `Kinematics::derivative` / `jacobian`、`Integrator::step` / `jacobian`（`kinematics.hpp` / `integrator.hpp`）
- Produces: `Kinematics::control_jacobian(state, control) -> Eigen::Matrix<double,3,2>`（∂f/∂u）、`Integrator::control_jacobian(state, control, dt) -> Eigen::Matrix<double,3,2>`（∂step/∂u）（Task 3 が使用）

制御ヤコビアンの定義（`u = (v, ω)`、`x = (x, y, θ)`）:
- **UnicycleKinematics** `f = (v cosθ, v sinθ, ω)`: `∂f/∂u = [[cosθ, 0], [sinθ, 0], [0, 1]]`
- **LinearizedUnicycleKinematics** `f = (v, v·θ, ω)`: `∂f/∂u = [[1, 0], [θ, 0], [0, 1]]`（`∂(vθ)/∂v = θ` は**状態依存**。定数ではない）

インテグレータの制御ヤコビアン `G = ∂step/∂u`（state Jacobian `jacobian()` と同じ評価点・同じ stage 構造）:
- **EulerIntegrator** `step = state + f·dt`: `G = kinematics->control_jacobian(state, control) · dt`
- **RK4Integrator**: `jacobian()` と同じ 4 stage。`B_i = control_jacobian(stage_i)`、`A_i = jacobian(stage_i)` とすると
  `C1 = B1`、`C2 = A2·(dt/2·C1) + B2`、`C3 = A3·(dt/2·C2) + B3`、`C4 = A4·(dt·C3) + B4`、`G = dt/6·(C1 + 2C2 + 2C3 + C4)`
- **ExactIntegrator**（unicycle 円弧）: `z = ω·dt/2`、`s = sinc(z)`、`angle = θ + z`、`s' = ds/dz = (z·cos z − sin z)/z²`（`|z| < 1e-8` では Taylor `s' ≈ −z/3 + z³/30`）。
  `G(0,0) = dt·cos(angle)·s`、`G(0,1) = v·dt²/2·(−sin(angle)·s + cos(angle)·s')`、
  `G(1,0) = dt·sin(angle)·s`、`G(1,1) = v·dt²/2·(cos(angle)·s + sin(angle)·s')`、
  `G(2,0) = 0`、`G(2,1) = dt`

- [ ] **Step 1: 失敗するテストを書く**

`test/test_kinematics.cpp` に閉形式テスト（θ ≠ 0 のサンプル）を、`test/test_integrator.cpp` に数値検証テストを追加。既存スタイルに従う:

```cpp
// --- test_kinematics.cpp ---
// Unicycle control Jacobian at theta != 0.
TEST(UnicycleKinematicsTest, ControlJacobian) {
    rsse::UnicycleKinematics k;
    rsse::State x; x << 1.0, 2.0, 0.7;
    rsse::Control u; u << 1.5, 0.3;
    const Eigen::Matrix<double,3,2> G = k.control_jacobian(x, u);
    EXPECT_NEAR(G(0,0), std::cos(0.7), 1e-12);
    EXPECT_NEAR(G(1,0), std::sin(0.7), 1e-12);
    EXPECT_NEAR(G(2,1), 1.0, 1e-12);
    EXPECT_DOUBLE_EQ(G(0,1), 0.0);
    EXPECT_DOUBLE_EQ(G(1,1), 0.0);
    EXPECT_DOUBLE_EQ(G(2,0), 0.0);
}

// Linearized control Jacobian: d(v*theta)/dv = theta (state-dependent).
TEST(LinearizedUnicycleKinematicsTest, ControlJacobian) {
    rsse::LinearizedUnicycleKinematics k;
    rsse::State x; x << 0.0, 0.0, 0.4;
    rsse::Control u; u << 1.0, 0.2;
    const Eigen::Matrix<double,3,2> G = k.control_jacobian(x, u);
    EXPECT_DOUBLE_EQ(G(0,0), 1.0);
    EXPECT_NEAR(G(1,0), 0.4, 1e-12);  // theta
    EXPECT_DOUBLE_EQ(G(2,1), 1.0);
    EXPECT_DOUBLE_EQ(G(0,1), 0.0);
    EXPECT_DOUBLE_EQ(G(1,1), 0.0);
    EXPECT_DOUBLE_EQ(G(2,0), 0.0);
}

// --- test_integrator.cpp (numeric validation for all three integrators) ---
// Control Jacobian matches central differences of step() w.r.t. control.
void expect_control_jacobian_matches_numeric(
        const rsse::Integrator& integrator, const rsse::State& x,
        const rsse::Control& u, double dt) {
    const Eigen::Matrix<double,3,2> G = integrator.control_jacobian(x, u, dt);
    const double eps = 1e-6;
    for (int i = 0; i < 2; ++i) {
        rsse::Control up = u, um = u;
        up[i] += eps; um[i] -= eps;
        const rsse::State sp = integrator.step(x, up, dt);
        const rsse::State sm = integrator.step(x, um, dt);
        const Eigen::Vector3d numeric = (sp - sm) / (2.0 * eps);
        for (int r = 0; r < 3; ++r) {
            EXPECT_NEAR(G(r, i), numeric[r], 1e-7)
                << "integrator row " << r << " col " << i;
        }
    }
}

TEST(IntegratorTest, EulerControlJacobianNumeric) {
    rsse::EulerIntegrator e(std::make_unique<rsse::UnicycleKinematics>());
    rsse::State x; x << 1.0, -2.0, 0.5;
    rsse::Control u; u << -1.0, 0.4;  // v < 0, omega != 0
    expect_control_jacobian_matches_numeric(e, x, u, 0.01);
}

TEST(IntegratorTest, Rk4ControlJacobianNumeric) {
    rsse::RK4Integrator r(std::make_unique<rsse::UnicycleKinematics>());
    rsse::State x; x << 0.0, 0.0, 0.9;
    rsse::Control u; u << 2.0, -0.3;
    expect_control_jacobian_matches_numeric(r, x, u, 0.01);
}

TEST(IntegratorTest, ExactControlJacobianNumeric) {
    rsse::ExactIntegrator ex;  // exact discards kinematics
    rsse::State x; x << 0.0, 0.0, 0.3;
    rsse::Control u; u << 1.0, 0.5;
    expect_control_jacobian_matches_numeric(ex, x, u, 0.01);
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_kinematics test_integrator && ctest --preset debug -R "test_kinematics|test_integrator"`
Expected: `control_jacobian` 未定義のためコンパイルエラー（valid な RED）

- [ ] **Step 3: 制御ヤコビアンを実装する**

`kinematics.hpp`: `Kinematics` に `virtual Eigen::Matrix<double,3,2> control_jacobian(const State& state, const Control& control) const = 0;`（または pure virtual でなく default）を追加。`UnicycleKinematics` / `LinearizedUnicycleKinematics` に上記閉形式を実装。`integrator.hpp`: `Integrator` に `virtual Eigen::Matrix<double,3,2> control_jacobian(const State& state, const Control& control, double dt) const = 0;` を追加。3 実装に上記 `G` を実装（`ExactIntegrator` は `sinc` の導関数 `s'` を Taylor 分岐付きで計算）。既存の `jacobian()` / `step()` は変更しない。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_kinematics test_integrator && ctest --preset debug -R "test_kinematics|test_integrator"`
Expected: PASS（閉形式 2 + 数値検証 3）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/kinematics.hpp \
        include/robot_simulator_state_estimation/integrator.hpp \
        test/test_kinematics.cpp test/test_integrator.cpp
git commit -m "[add] Add control Jacobians to Kinematics and Integrators."
```

### Task 3: KalmanFilter の制御共分散（Q への反映）

**Files:**
- Modify: `include/robot_simulator_state_estimation/kalman_filter.hpp`
- Test: `test/test_kalman_filter.cpp`

**Interfaces:**
- Consumes: `Integrator::control_jacobian`（Task 2）、`Eigen::Matrix2d`
- Produces: `KalmanFilter` の新コンストラクタ引数 `control_covariance`（既定 `Zero`）、`predict` での `Q += G·Σ_u·Gᵀ`（Task 4 が使用）

導出（ZOH 保持バイアスの扱い）: エンコーダは周期 `T` で 1 回チックを更新するが、予測は毎 `dt` 行う。1 エンコーダ周期にわたる追加共分散の総和を `G_T·Σ_v·G_Tᵀ` に一致させるため、毎ステップの制御共分散を `Σ_u = (T/dt)·Σ_v` とする（ZOH で速度が保持されるバイアス補正。Euler では厳密、RK4/Exact では一次近似 — ADR 承認済みの近似）。この係数を抜くと `Q` が `dt/T` 倍過小評価される。

- [ ] **Step 1: 失敗するテストを書く**

`test/test_kalman_filter.cpp` の既存スタイルで追加。既定の Euler インテグレータ・状態 `(0,0,0)`・制御 `(0,0)`・`q=0`・`Σ_u = diag(σv², σw²)` の手計算ケース:

```cpp
// With control_covariance = 0 (default), predict is bit-identical to before.
TEST(KalmanFilterTest, ZeroControlCovarianceLeavesQUnchanged) {
    // existing-style construction; run one predict; compare P to the
    // process-noise-only expectation (regression guard).
}

// Euler, state (0,0,0), control (0,0): F = I, G = [[dt,0],[0,0],[0,dt]].
// P_after = P0 + diag(dt^2*sigma_v^2, 0, dt^2*sigma_w^2).
TEST(KalmanFilterTest, ControlCovarianceAddsToQ) {
    const double dt = 0.01;
    const double sigma_v = 0.006415, sigma_w = 0.021392;
    Eigen::Matrix2d sigma_u; sigma_u << sigma_v*sigma_v, 0.0, 0.0, sigma_w*sigma_w;
    rsse::State x0 = rsse::State::Zero();
    Eigen::Matrix3d P0 = Eigen::Matrix3d::Identity();
    rsse::KalmanFilter kf(x0, P0, /*q_density=*/rsse::State::Zero(),
                          /*R=*/Eigen::Matrix2d::Zero(),
                          /*integrator=*/{}, sigma_u);
    rsse::Control u = rsse::Control::Zero();
    kf.predict(u, dt);
    // F = I (state 0, control 0, Euler), G = [[dt,0],[0,0],[0,dt]]
    // Q = G Sigma_u G^T = diag(dt^2 sigma_v^2, 0, dt^2 sigma_w^2)
    const Eigen::Matrix3d expected = P0 + Eigen::DiagonalMatrix<double,3>(
        dt*dt*sigma_v*sigma_v, 0.0, dt*dt*sigma_w*sigma_w);
    EXPECT_TRUE((kf.covariance() - expected).isZero(1e-12));
}

// theta != 0: G = [[cos(theta)*dt, 0],[sin(theta)*dt, 0],[0, dt]].
TEST(KalmanFilterTest, ControlCovarianceUsesThetaDependentG) {
    // state (0,0,theta), control (0,0): hand-compute G and expected P.
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_kalman_filter && ctest --preset debug -R test_kalman_filter`
Expected: `control_covariance` 引数未対応のためコンパイルエラー（valid な RED）

- [ ] **Step 3: 実装する**

`kalman_filter.hpp`: コンストラクタの**末尾**（`integrator` の後）に `const Eigen::Matrix2d& control_covariance = Eigen::Matrix2d::Zero()` を追加（既定値により既存の位置引数呼び出しは全て互換）。メンバ `control_covariance_` を保持。`predict` で `Q = diag(q²·dt)` の後、`G = integrator_->control_jacobian(x_, control, dt)`（予測前の推定値・`F` と同じ評価点）を計算し `Q += G * control_covariance_ * G.transpose();` を**無条件**に加える（`Σ_u = 0` なら何も足らない）。クラスコメントに「`Q` はプロセスノイズ `diag(q²·dt)` に制御ノイズ `G·Σ_u·Gᵀ`（オドメトリ融合時、量子化由来）を加える」と追記。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_kalman_filter && ctest --preset debug -R test_kalman_filter`
Expected: PASS（新規テスト + 既存の回帰テスト全て）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/kalman_filter.hpp \
        test/test_kalman_filter.cpp
git commit -m "[add] Add control-noise covariance to KalmanFilter prediction Q."
```

### Task 4: ファクトリ・ExperimentRunner への組み込み（純オドメトリモード）

**Files:**
- Modify: `include/robot_simulator_state_estimation/state_estimator_factory.hpp`
- Modify: `include/robot_simulator_state_estimation/experiment_runner.hpp`
- Modify: `include/robot_simulator_state_estimation/config.hpp`（コメントのみ）
- Test: `test/test_experiment_runner.cpp`

**Interfaces:**
- Consumes: `Odometry`（Task 1）、`KalmanFilter` の `control_covariance`（Task 3）、Plan A の `EncoderSensor` / `encoder_observations` / `RobotConfig` / `EncoderSensorConfig`
- Produces: `create_state_estimator` の第 4 引数 `control_covariance`、runner のオドメトリ ZOH・予測制御差し替え・純オドメトリモード・警告

- [ ] **Step 1: 失敗するテストを書く**

`test/test_experiment_runner.cpp` の既存スタイルで追加:

```cpp
// Initial odometry velocity is zero: with encoders on, the first predict uses
// control (0,0), so estimates[1] (t = dt) stays at initial_state. With encoders
// off, predict uses config_.control, so estimates[1] moves. The difference proves
// the odometry path is active.
TEST(ExperimentRunnerTest, InitialOdometryVelocityIsZero) {
    rsse::ExperimentConfig on;   // encoders on (default), estimator on
    on.estimator.enabled = true;
    on.sensors.gps.noise.enabled = false;  // deterministic GPS snaps
    rsse::ExperimentConfig off = on;
    off.sensors.encoders.enabled = false;

    const rsse::ExperimentResult r_on = rsse::ExperimentRunner(on).run();
    const rsse::ExperimentResult r_off = rsse::ExperimentRunner(off).run();

    // encoders on: first predict uses (0,0) -> estimate stays at initial_state.
    EXPECT_NEAR(r_on.estimates[1].state[0], on.initial_state[0], 1e-9);
    EXPECT_NEAR(r_on.estimates[1].state[1], on.initial_state[1], 1e-9);
    // encoders off: first predict uses config_.control -> estimate moves.
    const double moved = std::abs(r_off.estimates[1].state[0] - on.initial_state[0]);
    EXPECT_GE(moved, 0.005);
}

// Pure-odometry dead reckoning when GPS is disabled: observations empty,
// estimates still produced, and the initial (0,0) transient persists
// (no GPS correction), so final error is bounded but nonzero.
TEST(ExperimentRunnerTest, PureOdometryDeadReckoningWhenGpsDisabled) {
    rsse::ExperimentConfig config;  // encoders on (default)
    config.estimator.enabled = true;
    config.sensors.gps.enabled = false;
    const rsse::ExperimentResult result = rsse::ExperimentRunner(config).run();

    EXPECT_TRUE(result.observations.empty());
    const std::size_t n_steps = std::lround(
        config.simulation.duration / config.simulation.dt);
    EXPECT_EQ(result.estimates.size(), n_steps + 1);
    // Final estimate is close to truth but not exact (initial transient remains).
    const double err = (result.estimates.back().state.head<2>()
                        - result.trajectory.back().state.head<2>()).norm();
    EXPECT_GT(err, 1e-3);
    EXPECT_LT(err, 1.0);
}

// Estimator enabled without encoders: a warning is surfaced and the run completes
// using the commanded control for prediction.
TEST(ExperimentRunnerTest, WarnsWhenEstimatorEnabledWithoutEncoders) {
    rsse::ExperimentConfig config;  // estimator on, encoders off
    config.estimator.enabled = true;
    config.sensors.encoders.enabled = false;
    const rsse::ExperimentResult result = rsse::ExperimentRunner(config).run();

    ASSERT_EQ(result.warnings.size(), 1u);
    EXPECT_ne(result.warnings[0].find("encoders"), std::string::npos);
    EXPECT_FALSE(result.estimates.empty());
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_experiment_runner && ctest --preset debug -R test_experiment_runner`
Expected: 新規テストが FAIL（オドメトリ未組み込み・警告なし。valid な RED）

- [ ] **Step 3: ファクトリ・runner・設定コメントを実装する**

1. `state_estimator_factory.hpp`: `create_state_estimator` の末尾に `const Eigen::Matrix2d& control_covariance = Eigen::Matrix2d::Zero()` を追加し、`KalmanFilter` コンストラクタの第 6 引数として渡す（`"kf"` 分岐も同様に渡す。`LinearizedUnicycleKinematics` の制御ヤコビアンは Task 2 で定義済み）。
2. `experiment_runner.hpp`:
   - メンバ追加: `std::unique_ptr<Odometry> odometry_;`（encoders 有効時のみ non-null）、`Control odometry_control_ = Control::Zero();`、`std::optional<double> last_encoder_time_;`
   - ctor: encoders 有効なら `odometry_ = std::make_unique<Odometry>(config_.robot, config_.sensors.encoders.period)`。`estimator.enabled && encoders` なら `Σ_u = (period/dt) · odometry_->velocity_covariance()` を計算し `create_state_estimator(..., Σ_u)` に渡す。`estimator.enabled && !encoders` なら `warnings_.push_back("estimator is enabled but encoders are disabled; prediction uses the commanded control instead of wheel odometry.")`。
   - `run()` の予測制御（既存 line 129 の `config_.control`）を `(estimator_ && odometry_) ? odometry_control_ : config_.control` に差し替え。
   - Plan A のエンコーダ記録箇所で、ログ push の後: `last_encoder_time_` に値があれば `elapsed = time - *last_encoder_time_`、`odometry_control_ = odometry_->to_velocity(obs, elapsed)`、さもなくば（初回 t=0）何もしない（`odometry_control_` は `(0,0)` のまま = 初期速度要件。`to_velocity` は `elapsed = 0` で throw するため）。必ず `last_encoder_time_ = time` を更新。
3. `config.hpp`: estimator スキーマ・コメントに「オドメトリ融合が有効なとき `Q` はプロセスノイズに加え制御ノイズ `G·Σ_u·Gᵀ`（エンコーダ量子化由来）を含む」旨を追記（コード動作は変えない）。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS（全テスト。新規 3 テスト + 既存の回帰。特に `EstimatorTracksTruth`・`ReproducibleWithSameSeed`・`GpsDisabledEstimatorOn`・`PartialRWarningSurfaced` が green のまま）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/state_estimator_factory.hpp \
        include/robot_simulator_state_estimation/experiment_runner.hpp \
        include/robot_simulator_state_estimation/config.hpp \
        test/test_experiment_runner.cpp
git commit -m "[add] Fuse wheel odometry into estimator prediction with GPS update."
```

## 完了条件

- [ ] `Odometry` がチック → `(v, ω)` を変換し、速度共分散 `Σ_v` を名目周期から提供し、単体テストが通る
- [ ] `Kinematics` / `Integrator` の制御ヤコビアンが閉形式・数値検証の両方で正しい
- [ ] `KalmanFilter` が `control_covariance` 既定 `Zero` で後方互換（`Σ_u=0` のとき `Q` は従来と同一）
- [ ] `ExperimentRunner` がエンコーダ有効時にオドメトリ速度を ZOH で予測入力に使い、初期速度 `(0,0)`・GPS update 維持・純オドメトリモード（GPS off）が動作する
- [ ] 推定器有効・エンコーダ無効のときに警告が返る
- [ ] 設定キー・CLI フラグを新設していない
- [ ] `ctest --preset debug` 全パス、`cmake --preset release` でもビルドが通る