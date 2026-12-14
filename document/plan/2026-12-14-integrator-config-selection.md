# Integrator の設定／CLI 選択 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** シミュレータ／推定器ごとに Integrator を選ぶ JSON キー（`simulator.integrator` / `estimator.integrator`）と CLI フラグ（`--simulator-integrator` / `--estimator-integrator`）を追加し、推定器の既定を Euler から RK4 へ変更する（シミュレータの既定は `exact` のまま）。

**Architecture:** `SimulationConfig` / `EstimatorConfig` に文字列フィールドを追加し、パーサが受け付け、`validate_experiment_config` が値 ∈ {euler, rk4, exact} と `kf`+`exact` の禁止組み合わせを検査する。新規 `create_integrator(name, kinematics)` ヘルパ（`integrator.hpp`）を `create_state_estimator`（type ごとの Kinematics）と `ExperimentRunner`（ユニサイクル）が消費する。`NoisySimulator` は任意の Integrator 注入引数を持つ（既定 Exact で既存挙動を保存）。

**Tech Stack:** C++20, CMake, Eigen3, nlohmann/json, GoogleTest

**Spec:** `document/architecture_decision_record/2026-12-13-kinematics-integrator.md`（ADR：シミュレータ＝Exact／フィルタ＝離散化の非対称）と `document/plan/2026-12-13-kinematics-integrator.md` の Out of Scope 1・2。注意: 本計画は同計画の設計決定 2（「EKF は EulerIntegrator を既定に保つ」）を**覆す**。RK4 も離散化 Integrator であるため ADR の原則は保存される。設計決定 2 の本文は歴史記録として残し、差し替え注記を Task 6 で追記する。

## Global Constraints

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）
- CMake 3.21 以上。必ず preset を使う（`cmake --preset debug` / `ctest --preset debug`）
- テストは GoogleTest。`add_test` は実行ファイル 1 件につき 1 件の既存形式を維持（本計画は新規テスト実行ファイルを作らない）
- 各ディレクトリはホワイトリスト方式 `.gitignore`（本計画は新規ソースファイルを作らない。計画ファイル自体のエントリは本計画のコミット時に `document/plan/.gitignore` へ追加済み）
- コミットメッセージは `[add]` / `[fix]` / `[update]` / `[remove]` + 英語説明（動詞原形・末尾ピリオド）
- 許可する Integrator 値は `"euler"` / `"rk4"` / `"exact"` の 3 つのみ
- `estimator.type == "kf"` かつ `estimator.integrator == "exact"` は**拒否**（validation と factory ガードの両層）。`ekf` + `exact` は**許可**（精度を意図的に落として推定収束を調べる実験用）
- 各タスク完了後、フルスイート `ctest --preset debug` が通ること

## Review Focus

- **kf+exact は明示的に失敗しなければならない**: `ExactIntegrator` はユニサイクル専用で Kinematics を消費せず、`"kf"` は `LinearizedUnicycleKinematics` で定義されるため、黙って ekf 同様に動作すると `type: "kf"` の意味が消える。validation（Task 1）と factory ガード（Task 3）が所有するテストを持つ。
- **ekf+exact は拒否してはならない**: 意図された精度劣化実験の組み合わせ。Task 1・Task 3 のテストが受理を固定する。
- **既定変更（Euler→RK4）は、integrator 指定のない既存設定の推定器数値を変える**（ω≠0 で軌道が O(dt) 乖離）。意図された挙動変更であり、Task 3 が新既定を固定する。
- **CLI 値は parse 時点で検証しない**（`--estimator-type` と同じ流儀）: 不正値・不正組み合わせはマージ後の `validate_experiment_config` で表面化する。JSON+CLI 混合ケースを含む。Task 5 が手動検証所有。
- 上記以外に、ソフトウェアを使う人にとって噛みつきやすい未テストの失敗モードは確認済み・なし。

---

### Task 1: 設定スキーマ（フィールド＋パース＋検証＋既定値）

**Files:**
- Modify: `include/robot_simulator_state_estimation/type.hpp`（`SimulationConfig`）
- Modify: `include/robot_simulator_state_estimation/config.hpp`（`EstimatorConfig`＋スキーマ注释）
- Modify: `library/config.cpp`（`parse_simulator` / `parse_estimator` / `validate_experiment_config`）
- Test: `test/test_config.cpp`

**Interfaces:**
- Consumes: なし（先行タスクなし）
- Produces: `SimulationConfig::integrator`（`std::string`、既定 `"exact"`）、`EstimatorConfig::integrator`（`std::string`、既定 `"rk4"`）、JSON キー `simulator.integrator` / `estimator.integrator`、`validate_experiment_config` の検証規則。Task 2〜5 が依存する。

- [ ] **Step 1: 失敗するテストを書く**

`test/test_config.cpp` に追加する:

```cpp
// Integrator defaults: simulator "exact", estimator "rk4".
TEST(ExperimentConfigTest, IntegratorDefaults) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json("{}", config, error)) << error;
    EXPECT_EQ(config.simulation.integrator, "exact");
    EXPECT_EQ(config.estimator.integrator, "rk4");
}

// The integrator key is parsed in both sections.
TEST(ExperimentConfigTest, IntegratorParsed) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
                    R"({"simulator": {"integrator": "euler"},
                       "estimator": {"integrator": "exact"}})",
                    config, error))
        << error;
    EXPECT_EQ(config.simulation.integrator, "euler");
    EXPECT_EQ(config.estimator.integrator, "exact");
}

// Unknown keys and wrong types around the integrator fields are rejected.
TEST(ExperimentConfigTest, IntegratorUnknownKeyAndTypeRejected) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"simulator": {"integrators": "euler"}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
                     R"({"estimator": {"integrator": 42}})", config, error));
}

// Validation: values must be euler/rk4/exact; kf+exact is rejected;
// ekf+exact and kf+euler/rk4 are accepted.
TEST(ExperimentConfigTest, IntegratorValidation) {
    rsse::ExperimentConfig config;
    std::string error;

    config.simulation.integrator = "midpoint";
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    EXPECT_NE(error.find("simulator.integrator"), std::string::npos) << error;
    config.simulation.integrator = "exact";

    config.estimator.integrator = "midpoint";
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    EXPECT_NE(error.find("estimator.integrator"), std::string::npos) << error;
    config.estimator.integrator = "rk4";

    // kf + exact is rejected: ExactIntegrator is unicycle-only and has no
    // theta = 0 linearization.
    config.estimator.type = "kf";
    config.estimator.integrator = "exact";
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    EXPECT_NE(error.find("estimator.integrator"), std::string::npos) << error;

    // ekf + exact is allowed (deliberate precision-degradation experiment).
    config.estimator.type = "ekf";
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    // kf + euler / rk4 are allowed.
    config.estimator.type = "kf";
    config.estimator.integrator = "euler";
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
    config.estimator.integrator = "rk4";
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_config && ctest --preset debug -R test_config`
Expected: コンパイルエラー（`integrator` フィールド未定義）が valid な RED。

- [ ] **Step 3: 実装する**

1. `type.hpp` — `SimulationConfig` に追加:

```cpp
    // Integrator selection for the true trajectory: "euler", "rk4" or
    // "exact". Consumed by the experiment runner, which builds the
    // Integrator object; Simulator itself takes an injected object.
    std::string integrator = "exact";
```

2. `config.hpp` — `EstimatorConfig` の `type` の直後に追加:

```cpp
    std::string integrator = "rk4";  // filter integrator: "euler", "rk4" or
                                     // "exact" ("exact" is rejected with type "kf")
```

3. `config.hpp` のスキーマ注释 — `"simulator"` セクションに `"integrator": "exact",   // true-trajectory integrator: "euler", "rk4" or "exact"`、`"estimator"` セクションに `"integrator": "rk4",     // filter integrator: "euler", "rk4" or "exact" ("exact" is rejected with type "kf")` を追記。

4. `library/config.cpp`:
   - `parse_simulator`: `allowed` に `"integrator"` を追加し、`read_optional_string(sim, "integrator", config.simulation.integrator, error)` を呼ぶ。
   - `parse_estimator`: `allowed` に `"integrator"` を追加し、`read_optional_string(est, "integrator", config.integrator, error)` を呼ぶ。
   - `validate_experiment_config`:
     - `duration` 検査の直後に simulator 側: 値が 3 値でなければ `error = "simulator.integrator must be 'euler', 'rk4' or 'exact'"`。
     - `est.type` 検査の直後に estimator 側: 値が 3 値でなければ `error = "estimator.integrator must be 'euler', 'rk4' or 'exact'"`。続けて `type == "kf"` かつ `integrator == "exact"` なら `error = "estimator.integrator 'exact' is incompatible with estimator.type 'kf': the exact unicycle solution has no theta = 0 linearization"`。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS（フルスイート）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/type.hpp \
        include/robot_simulator_state_estimation/config.hpp \
        library/config.cpp test/test_config.cpp
git commit -m "[add] Add simulator.integrator and estimator.integrator config keys."
```

### Task 2: `create_integrator` ヘルパ

**Files:**
- Modify: `include/robot_simulator_state_estimation/integrator.hpp`
- Test: `test/test_integrator.cpp`（既存ファイル。`kTol` 定数はなくリテラル `1e-12` を使う既存流儀に従う）

**Interfaces:**
- Consumes: なし（Task 1 と並行可能）
- Produces: `inline std::unique_ptr<Integrator> create_integrator(const std::string& name, std::unique_ptr<Kinematics> kinematics)`。`"euler"` / `"rk4"` は Kinematics を包み、`"exact"` は Kinematics を使わず破棄（ユニサイクル専用閉形式）。未知の名前は `std::invalid_argument` をスロー。Task 3・4 が依存する。

- [ ] **Step 1: 失敗するテストを書く**

`test/test_integrator.cpp` に追加する（ω≠0 で 3 スキームが互いに異なるため、明示構築した Integrator とのステップ一致で固定する）:

```cpp
// --- create_integrator ---

// Each name builds the matching integrator; with omega != 0 the schemes
// differ, so each is pinned by a step match over several steps.
TEST(CreateIntegratorTest, BuildsIntegratorByName) {
    const rsse::State x0{0.0, 0.0, 0.5};
    const rsse::Control u{1.0, 0.5};
    const double dt = 0.01;

    {  // "euler" wraps the given kinematics
        auto integrator = rsse::create_integrator(
            "euler", std::make_unique<rsse::UnicycleKinematics>());
        rsse::EulerIntegrator expected(std::make_unique<rsse::UnicycleKinematics>());
        rsse::State state = x0;
        rsse::State expected_state = x0;
        for (int k = 0; k < 10; ++k) {
            state = integrator->step(state, u, dt);
            expected_state = expected.step(expected_state, u, dt);
            EXPECT_TRUE(state.isApprox(expected_state, 1e-12));
        }
    }
    {  // "rk4" wraps the given kinematics
        auto integrator = rsse::create_integrator(
            "rk4", std::make_unique<rsse::UnicycleKinematics>());
        rsse::RK4Integrator expected(std::make_unique<rsse::UnicycleKinematics>());
        rsse::State state = x0;
        rsse::State expected_state = x0;
        for (int k = 0; k < 10; ++k) {
            state = integrator->step(state, u, dt);
            expected_state = expected.step(expected_state, u, dt);
            EXPECT_TRUE(state.isApprox(expected_state, 1e-12));
        }
    }
    {  // "exact" ignores the kinematics argument (unicycle-only closed form)
        auto integrator = rsse::create_integrator(
            "exact", std::make_unique<rsse::UnicycleKinematics>());
        rsse::ExactIntegrator expected;
        rsse::State state = x0;
        rsse::State expected_state = x0;
        for (int k = 0; k < 10; ++k) {
            state = integrator->step(state, u, dt);
            expected_state = expected.step(expected_state, u, dt);
            EXPECT_TRUE(state.isApprox(expected_state, 1e-12));
        }
    }
}

// An unknown name throws std::invalid_argument.
TEST(CreateIntegratorTest, UnknownNameThrows) {
    EXPECT_THROW(rsse::create_integrator(
                     "midpoint", std::make_unique<rsse::UnicycleKinematics>()),
                 std::invalid_argument);
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_integrator && ctest --preset debug -R test_integrator`
Expected: コンパイルエラー（`create_integrator` 未定義）が valid な RED。

- [ ] **Step 3: `include/robot_simulator_state_estimation/integrator.hpp` に実装する**

`<stdexcept>` と `<string>` のインクルードを追加し、名前空間末尾に inline 関数を置く。シグネチャとテストから決まる本体は自明（3 分岐の switch）。`"exact"` の分岐では `kinematics` は使われず破棄されること注記する。エラーメッセージは `"create_integrator: unknown integrator '" + name + "'"`。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS（フルスイート）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/integrator.hpp test/test_integrator.cpp
git commit -m "[add] Add create_integrator factory helper."
```

### Task 3: factory が `estimator.integrator` から Integrator を組む

**Files:**
- Modify: `include/robot_simulator_state_estimation/state_estimator_factory.hpp`
- Test: `test/test_state_estimator_factory.cpp`

**Interfaces:**
- Consumes: `create_integrator`（Task 2）、`EstimatorConfig::integrator`（Task 1）
- Produces: `create_state_estimator` が `config.integrator` からフィルタの Integrator を選ぶ。`kf` + `exact` は `std::invalid_argument`。

- [ ] **Step 1: 失敗するテストを書く**

`test/test_state_estimator_factory.cpp` を更新する:

1. `BuildsFilterByType` を**新既定（RK4）で更新**する: 期待値を `RK4Integrator(UnicycleKinematics)` / `RK4Integrator(LinearizedUnicycleKinematics)` のステップ一致に変更（EKF 側は既存ループ構造のまま、積分器のみ差し替え。KF 側の手計算 Euler 初手 `{0.01, 0.005, 0.505}` は削除し、下記の新テストへ移す）。テストコメントの「predicts with Euler」記述も RK4 に更新。
2. 新規 `BuildsFilterWithExplicitEulerIntegrator`: `config.integrator = "euler"` で旧固定を保存 — EKF は `EulerIntegrator(Unicycle)` との一致、KF は手計算初手 `{0.01, 0.005, 0.505}`（derivative = (v, v·θ, ω) = (1, 0.5, 0.5)）＋ `EulerIntegrator(Linearized)` とのループ一致。
3. 新規 `BuildsEkfWithExactIntegrator`: `type = "ekf"`, `integrator = "exact"` → `ExactIntegrator` のステップと一致（ω≠0、10 ステップ）。許可された組み合わせの固定。
4. 新規 `KfWithExactIntegratorThrows`: `type = "kf"`, `integrator = "exact"` → `std::invalid_argument`（factory ガード。validation は Task 1 が所有）。
5. 新規 `UnknownIntegratorThrows`: `integrator = "midpoint"` → `std::invalid_argument`（`create_integrator` 由来）。

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_state_estimator_factory && ctest --preset debug -R test_state_estimator_factory`
Expected: FAIL（新テストは factory がまだ Euler 固定のためステップ不一致／例外なし）。

- [ ] **Step 3: `create_state_estimator` を実装する**

- `"ekf"`: `create_integrator(config.integrator, std::make_unique<UnicycleKinematics>())` を注入。
- `"kf"`: `config.integrator == "exact"` なら `std::invalid_argument` をスロー（深層防御 — `ExperimentRunner` は validation を経由せず C++ から直接構築されうるため。ユーザー向け検査は Task 1 の validation が所有）。それ以外は `create_integrator(config.integrator, std::make_unique<LinearizedUnicycleKinematics>())` を注入。
- 未知の type は従来どおりスロー。
- クラス注释を更新: 既定 Integrator は RK4、type ごとの Kinematics、kf+exact は上流の validation で拒否される契約を明記。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS（フルスイート。既定変更の影響を受ける `test_experiment_runner` / `test_kalman_filter` もここで確認する — 直線運動テストは全 Integrator で一致し、KalmanFilter テストは注入済みなので無影響の見込み）。

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/state_estimator_factory.hpp \
        test/test_state_estimator_factory.cpp
git commit -m "[update] Select the filter integrator from estimator.integrator."
```

### Task 4: `NoisySimulator` 注入＋`ExperimentRunner` 配線

**Files:**
- Modify: `include/robot_simulator_state_estimation/noisy_simulator.hpp`
- Modify: `include/robot_simulator_state_estimation/experiment_runner.hpp`
- Test: `test/test_noisy_simulator.cpp`, `test/test_experiment_runner.cpp`

**Interfaces:**
- Consumes: `create_integrator`（Task 2）、`SimulationConfig::integrator`（Task 1）
- Produces: `NoisySimulator(const SimulationConfig&, const State&, std::unique_ptr<ProcessNoiseModel>, std::mt19937&, std::unique_ptr<Integrator> integrator = std::make_unique<ExactIntegrator>())`。`ExperimentRunner` は設定からシミュレータ Integrator を構築して注入する。

- [ ] **Step 1: 失敗するテストを書く**

`test/test_noisy_simulator.cpp` に追加:

```cpp
// An injected integrator drives the trajectory: with a null process-noise
// model the result matches a Simulator stepped with the same integrator, and
// (omega != 0, large dt) differs from the default Exact trajectory, proving
// the injection took effect.
TEST(NoisySimulatorTest, InjectedIntegratorDrivesTrajectory) {
    rsse::SimulationConfig cfg;
    cfg.dt = 0.5;
    std::mt19937 rng(42);  // unused with null process noise; required by ctor
    rsse::NoisySimulator noisy(cfg, rsse::State::Zero(), nullptr, rng,
                               std::make_unique<rsse::EulerIntegrator>(
                                   std::make_unique<rsse::UnicycleKinematics>()));
    rsse::Simulator euler_ref(cfg, rsse::State::Zero(),
                              std::make_unique<rsse::EulerIntegrator>(
                                  std::make_unique<rsse::UnicycleKinematics>()));
    rsse::Simulator exact_ref(cfg);  // default Exact for the contrast
    const rsse::Control u{1.0, 0.2};
    for (int k = 0; k < 10; ++k) {
        noisy.step(u);
        euler_ref.step(u);
        exact_ref.step(u);
        EXPECT_TRUE(noisy.state().isApprox(euler_ref.state(), kTol));
        EXPECT_FALSE(noisy.state().isApprox(exact_ref.state(), kTol));  // != Exact
    }
}
```

`test/test_experiment_runner.cpp` に追加:

```cpp
// simulator.integrator = "euler" is wired through: the trajectory matches a
// manually Euler-stepped Simulator and differs from the Exact default.
TEST(ExperimentRunnerTest, SimulatorIntegratorEulerWiring) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.5;
    config.simulation.duration = 1.0;
    config.control = rsse::Control{1.0, 0.2};  // omega != 0 distinguishes schemes
    config.process_noise.enabled = false;
    config.sensors.gps.enabled = false;
    config.estimator.enabled = false;
    config.simulation.integrator = "euler";

    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();

    rsse::Simulator euler_ref(config.simulation, config.initial_state,
                              std::make_unique<rsse::EulerIntegrator>(
                                  std::make_unique<rsse::UnicycleKinematics>()));
    rsse::Simulator exact_ref(config.simulation, config.initial_state);
    ASSERT_EQ(result.trajectory.size(), 3u);  // t = 0, 0.5, 1.0
    EXPECT_TRUE(result.trajectory[0].state.isApprox(config.initial_state, 1e-12));
    for (std::size_t k = 1; k < result.trajectory.size(); ++k) {
        euler_ref.step(config.control);
        exact_ref.step(config.control);
        EXPECT_TRUE(result.trajectory[k].state.isApprox(euler_ref.state(), 1e-12));
        EXPECT_FALSE(result.trajectory[k].state.isApprox(exact_ref.state(), 1e-12));
    }
}

// Default: the simulator integrator is Exact.
TEST(ExperimentRunnerTest, SimulatorIntegratorDefaultsToExact) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.5;
    config.simulation.duration = 1.0;
    config.control = rsse::Control{1.0, 0.2};
    config.process_noise.enabled = false;
    config.sensors.gps.enabled = false;
    config.estimator.enabled = false;

    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();

    rsse::Simulator exact_ref(config.simulation, config.initial_state);
    ASSERT_EQ(result.trajectory.size(), 3u);
    EXPECT_TRUE(result.trajectory[0].state.isApprox(config.initial_state, 1e-12));
    for (std::size_t k = 1; k < result.trajectory.size(); ++k) {
        exact_ref.step(config.control);
        EXPECT_TRUE(result.trajectory[k].state.isApprox(exact_ref.state(), 1e-12));
    }
}
```

注: 参照 Simulator は t=0 で初期状態、k 番目サンプルの直前で `step()` する（recorded サンプルと同期）。dt=0.5・ω=0.2 では 1 ステップごとに Euler≠Exact の差が ~1e-3 規模となり、`1e-12` の不一致判定は安定する。`test_experiment_runner.cpp` に `integrator.hpp` / `kinematics.hpp` / `simulator.hpp` のインクルードを追加する。

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_noisy_simulator test_experiment_runner && ctest --preset debug -R "NoisySimulator|ExperimentRunner"`
Expected: コンパイルエラー（`NoisySimulator` の第 5 引数なし）が valid な RED。

- [ ] **Step 3: 実装する**

1. `noisy_simulator.hpp`: 第 5 引数 `std::unique_ptr<Integrator> integrator = std::make_unique<ExactIntegrator>()` を追加し、メンバ初期化で `simulator_(config, initial_state, std::move(integrator))` へ渡す。注释に「既定 Exact で既存の 4 引数呼び出しの挙動を保存」と書く。`integrator.hpp` のインクルードは `simulator.hpp` 経由で取れるが、明示的に追加する。
2. `experiment_runner.hpp`: `simulator_` の初期化で NoisySimulator の第 5 引数に `create_integrator(config.simulation.integrator, std::make_unique<UnicycleKinematics>())` を渡す。`integrator.hpp` / `kinematics.hpp` のインクルードを明示追加。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS（フルスイート）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/noisy_simulator.hpp \
        include/robot_simulator_state_estimation/experiment_runner.hpp \
        test/test_noisy_simulator.cpp test/test_experiment_runner.cpp
git commit -m "[update] Wire simulator.integrator through NoisySimulator and ExperimentRunner."
```

### Task 5: CLI フラグ

**Files:**
- Modify: `source/main.cpp`

**Interfaces:**
- Consumes: `SimulationConfig::integrator` / `EstimatorConfig::integrator`（Task 1）
- Produces: `--simulator-integrator <euler|rk4|exact>` / `--estimator-integrator <euler|rk4|exact>`

- [ ] **Step 1: 実装する**（`main.cpp` に単体テストハースがないため、このタスクは実装＋手動検証）

1. `std::optional<std::string> opt_simulator_integrator;` / `opt_estimator_integrator;` を追加。
2. パース分岐は `--estimator-type` を模倣（値は parse 時点で検証しない。`validate_experiment_config` がマージ後に検査する旨の注释を付す）。
3. usage に追記:

```
  --simulator-integrator <euler|rk4|exact>
                        true-trajectory integrator (default exact)
  --estimator-integrator <euler|rk4|exact>
                        filter integrator         (default rk4)
```

4. マージ: `if (opt_simulator_integrator) { config.simulation.integrator = *opt_simulator_integrator; }`、`--estimator-integrator` も同様。

- [ ] **Step 2: 手動検証する**（`/tmp/opencode` に出力）

```bash
cmake --build --preset debug --parallel
./build/debug/source/robot_simulator_state_estimation --help   # 両フラグが表示される
# 正常系: Euler シミュレータ、exit 0
./build/debug/source/robot_simulator_state_estimation \
    --simulator-integrator euler --duration 1 --out none --gps-out none
# 不正値: exit 1、エラーに "estimator.integrator"
./build/debug/source/robot_simulator_state_estimation --estimator-integrator midpoint --out none --gps-out none
# 不正組み合わせ kf+exact: exit 1
./build/debug/source/robot_simulator_state_estimation \
    --estimator on --estimator-type kf --estimator-integrator exact --out none --gps-out none
# 混合ケース: JSON euler + CLI rk4 → CLI が勝ち exit 0
echo '{"estimator": {"enabled": true, "integrator": "euler"}}' > /tmp/opencode/mix.json
./build/debug/source/robot_simulator_state_estimation \
    --config /tmp/opencode/mix.json --estimator-integrator rk4 --duration 1 --out none --gps-out none
```

- [ ] **Step 3: フルスイートを確認してコミットする**

Run: `ctest --preset debug` → PASS

```bash
git add source/main.cpp
git commit -m "[add] Add --simulator-integrator and --estimator-integrator CLI flags."
```

### Task 6: 旧計画の参照更新

**Files:**
- Modify: `document/plan/2026-12-13-kinematics-integrator.md`

**Interfaces:**
- Consumes: なし（ドキュメントのみ）
- Produces: なし

- [ ] **Step 1: 追記する（本文は書き換えない — `2026-12-14-lkf-integrator-reexpression.md` の Task 3 と同じ慣習）**

1. Out of Scope 1（「Integrator の設定／CLI 選択」）の末尾に「（のち `2026-12-14-integrator-config-selection.md` で実装。）」を補記。
2. Out of Scope 2（「`NoisySimulator` / `ExperimentRunner` への Integrator 注入」）の末尾に同旨を補記。
3. 設計決定 2 の節（「### 2. EKF は EulerIntegrator を既定に保つ」）の末尾に「（のち `2026-12-14-integrator-config-selection.md` で覆す: 推定器の既定は RK4。ADR の『フィルタは離散化 Integrator を使う』原則は保存される。本節は歴史記録として残す。）」を補記。

- [ ] **Step 2: コミットする**

```bash
git add document/plan/2026-12-13-kinematics-integrator.md
git commit -m "[update] Point the deferred integrator selection at the config-selection plan."
```