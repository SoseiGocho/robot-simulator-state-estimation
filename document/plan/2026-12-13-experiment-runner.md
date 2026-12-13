# 実行ループのライブラリ抽出（ExperimentRunner）実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** `source/main.cpp` に埋没している「実験ループ」（プロセスノイズ／GPS センサ／推定器の配線＋シミュレーションループ＋R 導出）を `ExperimentRunner` クラスとしてライブラリへ抽出し、CLI を薄いシェルにする。

**Architecture:** 新規 `ExperimentRunner`（header-only）が `ExperimentConfig` を受け取り、全コンポーネント（`NoisySimulator`・GPS まわり・`StateEstimator`）を構築して `run()` でループを回し、`ExperimentResult`（軌道・観測・推定値・警告のベクタ）を返す。CSV 書き出しとサマリ出力は main に残す（計算と I/O の分離）。R 導出ロジックは `derive_observation_covariance` としてライブラリ関数へ切り出し、非致命警告は `ExperimentResult.warnings` に積む。

**Tech Stack:** C++20, CMake (preset), Eigen3, nlohmann/json, GoogleTest

**Spec:** なし。2026-12-13 のコードベース設計レビュー（実行ループの抽象化不存在）に起因するリファクタリングであり、設計決定とその意図は本計画の「設計決定と意図」節に記録する。

## Global Constraints

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）
- CMake 3.21 以上。必ず preset（debug / release）を使う。ビルド出力は `build/debug` / `build/release`
- サブモジュール（Eigen3 / nlohmann/json / GoogleTest）は `third_party/` 配下
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）。新規ファイルは必ず該当ディレクトリの `.gitignore` に `!/ファイル名` を追記する
- **本計画は純リファクタリング**。既存の挙動（RNG シード・ループ順序・CSV 内容・サマリ文本）を完全に保存する。挙動変更を伴う指摘（RNG シード相関など）は別計画に回す（→ Out of Scope 1）
- タスク依存: Task 2 は Task 1 の `derive_observation_covariance` を使う。Task 3 は Task 2 の `ExperimentRunner` を使う。順序厳守
- `experiment_runner.hpp` は header-only（`Simulator` / `NoisySimulator` / 両フィルタと同じ流儀）。`library/` に新規 `.cpp` は増やさない
- 新規テスト実行ファイル `test_experiment_runner` のため、`test/CMakeLists.txt` に `add_executable` / `target_link_libraries` / `add_test` の 3 セットを、`test/.gitignore` に `!/test_experiment_runner.cpp` を追記する。あわせて AGENTS.md の test 一覧にも追記する
- 前提: `NoisySimulator`・`GpsSensor`・`ObservationSchedule`・`NoiseModel`・`ProcessNoiseModel`・`create_state_estimator`・各 CSV ライタはすべて実装済み（本計画はそれらを組み替えるのみ）

## 設計決定と意図

以下の決定は 2026-12-13 の会話でなされ、ユーザー確認済み。実装者が判断を復元できるよう、却下した選択肢と理由も含めて記録する。

### 1. runner はデータのみを返し、CSV 書き出しは main に残す

`ExperimentRunner::run()` は `ExperimentResult`（`trajectory` / `observations` / `estimates` / `warnings` のベクタ）を返すだけ。CSV 書き出し（`write_csv` / `write_observation_csv` / `write_estimate_csv`）とサマリ出力は main に残す。

**理由:** 計算と I/O の分離。ロードマップの WebUI／Python インターフェース／SQLite 蓄積は `ExperimentResult` を直接消費でき、ファイルシステムを経由しない。CSV ライタは既にライブラリ関数としてテスト済みなので、main はそれを呼ぶだけでよい。

却下した代替: **runner が `config.output` に従って CSV も書く**。main はさらに薄くなるが、runner が I/O を持ち、WebUI／Python で結果をファイル経由で受け取ることになる。

### 2. API は `run()` のみ（`step()` / `reset()` は将来の WebUI 用）

現状はバッチ実行の `ExperimentResult run()` のみ。

**重要:** インタラクティブな WebUI（リアルタイム描画）には `step()`（1 歩進める）と `reset()`（初期状態へ戻す）が必要になる。本計画では実装しないが、`ExperimentRunner` の内部構造（コンストラクタでセットアップ、`run()` がループ）は、将来 `step()` / `reset()` を**後方互換で追加できる**形にしておくこと。`run()` は 1 回実行を想定する（2 回目の `run()` は最終状態から続き得るため不可。`reset()` は将来課題）。

却下した代替: **最初から `step()` / `finished()` / `time()` 基底の API**。WebUI のリアルタイム需要に直接応えるが、現状その消費者おらず YAGNI。`run()` を内部ループとして持てば、後から `step()` を公開しても非破壊で追加できる。

### 3. R 導出はライブラリ関数へ移し、警告は `ExperimentResult.warnings` へ

現状 main.cpp:548-559 にある R 導出（`r_x` / `r_y` 両方指定 → `diag(r_x², r_y²)`、さもなくば GPS ノイズの `covariance()`、GPS ノイズ無効時は零）と「片方のみ指定」警告を、ライブラリ関数 `derive_observation_covariance` へ切り出す。runner がこれを呼び、警告は `ExperimentResult.warnings` に積み、main が stderr へ出力する。

**理由:** 導出ロジックが main に置かれる限りテストされず、WebUI／Python が同じ規則を再実装することになる。関数化すれば単体テスト可能になり、runner から再利用される。

却下した代替:
- **main に残す（runner は完成済み R を受け取る）**: 現状踏襲だが、導出ロジックがテストされないまま。
- **「片方のみ指定」を検証エラーに昇格**: 挙動変更（警告 → 拒否）を伴う。純リファクタリングの方針に反する。

### 4. CLI テストは unit ＋ 手動検証

ループの挙動は `test_experiment_runner.cpp` の自動テストで固める。CLI（引数解析 → 設定マージ → CSV 出力 → サマリ）は既存 EKF／KF 計画と同じく**手動検証ステップ**を置く。バイナリ起動を伴う自動統合テストは基盤整備のコスト（Windows CI 含む cross-platform）があるため別タスクに切り出す（→ Out of Scope 4）。

却下した代替: **CLI 統合テストを今追加する**。回帰防止は強くなるが、テストから実行ファイルのパスを解決する cross-platform 基盤が必要で、本計画のスコープを超える。

### 5. 挙動保存（純リファクタリング）

`process_rng` と `gps_rng` はともに `config.simulation.seed` でシードする現状を維持する（RNG シード相関の修正は Out of Scope 1）。ループ順序（t=0 の初期化 → k=1..n_steps で `estimator->predict` → `noisy_sim.step` → 軌道記録 → due なら観測 → 推定値記録）、CSV 内容、サマリ文本も完全に同一に保つ。Task 3 でリファクタリング前後の CSV を diff して回帰を確認する。

## Review Focus

- **推定器有効・GPS 無効の組み合わせ**: 観測が一切来ず予測のみになる（航位推測）。runner がクラッシュせず、推定値が有限であることを Task 2 のテスト `GpsDisabledEstimatorOn` で固定する。
- **`r_x` / `r_y` の片方のみ指定**: 警告が出て R は GPS ノイズ covariance（または零）へフォールバックする。Task 1 の `PartialRSetsWarning` と Task 2 の `PartialRWarningSurfaced` で固定する。
- **再現性（RNG 所有権が runner へ移転）**: 同一設定・同一シードで 2 回実行し結果が一致すること。runner が RNG をメンバ所有に変えても破綻しないことを Task 2 の `ReproducibleWithSameSeed` で固定する。
- **観測時刻の浮動小数境界**: GPS period が dt の整数倍にならない場合、境界ステップの取りこぼし／重複が起き得る。Task 2 のテストは period=0.1・dt=0.01（整数倍）で曖昧さを避け、非整数倍は既存 `ObservationSchedule` のテスト（tolerance 1e-9）に委ねる。
- **`duration / dt` が整数にならない場合**: `n_steps = lround(duration / dt)` の丸めは既存挙動。runner もこれを維持する（Task 3 の手動検証で確認。新規テストは追加しない）。
- 上記以外に、ソフトウェアを使う人にとって噛みつきやすい未テストの失敗モードは確認済み・なし。

## Out of Scope（今回は実装しないこと）

以下は明示的にスコープ外。必要になったら別途計画を書くこと。

1. **RNG シード相関の修正**: `process_rng` と `gps_rng` が同一シード（`config.simulation.seed`）で related になる設計レビュー指摘 #6。本計画は現状を維持。シードから別系列を導出する修正は別計画。
2. **`step()` / `reset()` インタラクティブ API**: リアルタイム WebUI 用（設計決定 2）。将来、後方互換で追加する。
3. **その他の設計レビュー指摘**: 運動モデルの統一（#2）、フィルタ重複排除（#3）、Sensor 抽象（#5）、θ wrap 不変条件の集約、CLI パッタの table 化などはそれぞれ別計画。
4. **CLI 統合テスト基盤**: バイナリ起動して CSV 内容・終了コードを検証する自動テスト（設計決定 4）。
5. **制御入力の CSV 記録**: 出力だけでは実験を完全再生できない問題（SQLite ロードマップに関係）。別計画。
6. **runner の再実行可能性**: `run()` の複数回呼び出し／`reset()`。現状は 1 回実行。

---

### Task 1: R 導出ヘルパ `derive_observation_covariance`

**Files:**
- Modify: `include/robot_simulator_state_estimation/state_estimator_factory.hpp`（関数追加）
- Test: `test/test_kf.cpp`（factory テスト節の拡張）

**Interfaces:**
- Consumes: `EstimatorConfig`（`config.hpp`）、`NoiseModel`（`noise_model.hpp`）
- Produces: `Eigen::Matrix2d derive_observation_covariance(const EstimatorConfig& est, const NoiseModel* gps_noise, std::string& warning)` — namespace `robot_simulator_state_estimation` の free function（`create_state_estimator` と同じヘッダ・inline）

挙動仕様（現状 main.cpp:548-559 の忠実な抽出）:
- `est.r_x` と `est.r_y` が**両方**指定されていれば `R = diag(r_x², r_y²)`（非対角 0）。
- さもなくば `R = gps_noise ? gps_noise->covariance() : Eigen::Matrix2d::Zero()`。
- `r_x` / `r_y` の一方のみが指定（`has_value()` が異なる）とき、`warning` に `"only one of estimator.r_x / estimator.r_y is set; R is derived from the GPS noise covariance instead."` を代入（`"Warning: "` 接頭辞と改行は main 側の責務）。それ以外は `warning` を空にする。

- [x] **Step 1: 失敗するテストを書く**

`test/test_kf.cpp` に `#include "robot_simulator_state_estimation/noise_model.hpp"` を追加し、末尾に `// --- derive_observation_covariance ---` 節を新設する:

```cpp
// Both r_x and r_y set: R = diag(r_x^2, r_y^2), no warning.
TEST(DeriveObservationCovarianceTest, ExplicitBothComponents) {
    rsse::EstimatorConfig est;
    est.r_x = 0.5; est.r_y = 0.3;
    std::string warning = "sentinel";
    const Eigen::Matrix2d R = rsse::derive_observation_covariance(est, nullptr, warning);
    EXPECT_DOUBLE_EQ(R(0, 0), 0.25);
    EXPECT_DOUBLE_EQ(R(1, 1), 0.09);
    EXPECT_DOUBLE_EQ(R(0, 1), 0.0);
    EXPECT_TRUE(warning.empty());
}

// Neither set + GPS noise present: R = gps_noise->covariance(), no warning.
TEST(DeriveObservationCovarianceTest, FallbackToGpsNoise) {
    rsse::EstimatorConfig est;  // r_x / r_y unset
    const rsse::GaussianNoise noise(0.2);  // covariance = 0.04 * I
    std::string warning = "sentinel";
    const Eigen::Matrix2d R = rsse::derive_observation_covariance(est, &noise, warning);
    EXPECT_TRUE(R.isApprox(0.04 * Eigen::Matrix2d::Identity(), 1e-12));
    EXPECT_TRUE(warning.empty());
}

// Neither set + no GPS noise: R = 0, no warning.
TEST(DeriveObservationCovarianceTest, FallbackToZero) {
    rsse::EstimatorConfig est;
    std::string warning = "sentinel";
    const Eigen::Matrix2d R = rsse::derive_observation_covariance(est, nullptr, warning);
    EXPECT_TRUE(R.isApprox(Eigen::Matrix2d::Zero(), 1e-12));
    EXPECT_TRUE(warning.empty());
}

// Only r_x set: falls back to GPS covariance and sets the warning.
TEST(DeriveObservationCovarianceTest, PartialRSetsWarning) {
    rsse::EstimatorConfig est;
    est.r_x = 0.5;  // r_y unset
    const rsse::GaussianNoise noise(0.2);
    std::string warning;
    const Eigen::Matrix2d R = rsse::derive_observation_covariance(est, &noise, warning);
    EXPECT_TRUE(R.isApprox(0.04 * Eigen::Matrix2d::Identity(), 1e-12));  // GPS fallback
    EXPECT_FALSE(warning.empty());
}
```

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_kf && ctest --preset debug -R test_kf`
Expected: コンパイルエラー（`derive_observation_covariance` 未定義）— valid な RED

- [x] **Step 3: `state_estimator_factory.hpp` に実装する**

`#include "robot_simulator_state_estimation/noise_model.hpp"` を追加し、`create_state_estimator` の直後に inline free function `derive_observation_covariance` を置く。doc comment に「`r_x` / `r_y` 両方指定時は `diag(r_x², r_y²)`、さもなくば GPS ノイズ covariance（無効時零）。片方のみ指定時は `warning` を設定」と書く。本体は上記挙動仕様どおり（分岐は `est.r_x.has_value() != est.r_y.has_value()` で警告判定、`est.r_x.has_value() && est.r_y.has_value()` で明示 R 判定）。

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_kf && ctest --preset debug -R test_kf`
Expected: PASS

- [x] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/state_estimator_factory.hpp test/test_kf.cpp
git commit -m "[add] Add derive_observation_covariance helper for estimator R derivation."
```

### Task 2: `ExperimentResult` と `ExperimentRunner`

**Files:**
- Create: `include/robot_simulator_state_estimation/experiment_runner.hpp`
- Modify: `include/robot_simulator_state_estimation/.gitignore`（`!/experiment_runner.hpp` 追記）
- Test: `test/test_experiment_runner.cpp`（新規実行ファイル）
- Modify: `test/CMakeLists.txt`（`test_experiment_runner` の 3 セット追加）
- Modify: `test/.gitignore`（`!/test_experiment_runner.cpp` 追記）
- Modify: `AGENTS.md`（test 一覧に `test_experiment_runner` を追記）

**Interfaces:**
- Consumes: `ExperimentConfig`（`config.hpp`）、`NoisySimulator`・`ProcessNoiseModel`・`create_process_noise_model`（`noisy_simulator.hpp` / `process_noise.hpp`）、`GpsSensor`（`gps_sensor.hpp`）、`ObservationSchedule`（`observation_schedule.hpp`）、`NoiseModel`・`create_noise_model`（`noise_model.hpp`）、`derive_observation_covariance`・`create_state_estimator`（Task 1 / `state_estimator_factory.hpp`）、`TrajectoryPoint` / `ObservationSample` / `EstimateSample`（`csv_writer.hpp`）、`StateEstimator`（`state_estimator.hpp`）
- Produces:
  - `struct ExperimentResult { std::vector<TrajectoryPoint> trajectory; std::vector<ObservationSample> observations; std::vector<EstimateSample> estimates; std::vector<std::string> warnings; };`
  - `class ExperimentRunner` — コンストラクタ `explicit ExperimentRunner(const ExperimentConfig& config)`、メソッド `ExperimentResult run()`

実装方針（header-only・`experiment_runner.hpp`）:
- メンバ（**宣言順が重要**）: `config_` → `process_rng_`（`std::mt19937`、`config.simulation.seed` でシード）→ `gps_rng_`（同）→ `gps_noise_`（`unique_ptr<NoiseModel>`）→ `gps_schedule_`（`unique_ptr<ObservationSchedule>`）→ `gps_sensor_`（`GpsSensor`、値）→ `simulator_`（`NoisySimulator`）→ `estimator_`（`unique_ptr<StateEstimator>`）→ `warnings_`（`std::vector<std::string>`）。
  - **ハマりどころ:** `NoisySimulator` は `process_rng_` への**非所有ポインタ**を保持する。`process_rng_` は `simulator_` より前に宣言し、初期化順で先に構築されるようにする。
  - `ExperimentRunner` はコピー・ムーブ禁止（`unique_ptr` メンバ＋`NoisySimulator` の rng 非所有ポインタが所有権の移転を許さない）。`= delete` を明示する。
- コンストラクタ: `config_` をコピー。`process_noise.enabled` なら `create_process_noise_model`、でなければ nullptr を `NoisySimulator` へ渡して `simulator_` を構築（rng は `process_rng_` への参照）。`sensors.gps.enabled` なら `gps_schedule_` と（`noise.enabled` なら）`gps_noise_` を作成。`estimator.enabled` なら `derive_observation_covariance(config.estimator, gps_noise_.get(), warning)` で R を導出し（警告は `warnings_` へ）、`create_state_estimator(config.estimator, config.initial_state, R)` で `estimator_` を作成。
- `run()`: main.cpp:563-612 のループを忠実に再現。`n_steps = lround(duration / dt)`。`t=0`: 軌道点を push、`gps_schedule_->due(0.0)` なら観測を計算して記録＋`estimator_->update`、推定値を push。`k=1..n_steps`: `estimator_->predict(control, dt)` → `simulator_.step(control)` → 軌道点 push → `due(time)` なら観測計算＋記録＋`estimator_->update` → 推定値 push。観測計算は `gps_sensor_.observe(simulator_.state())` を `gps_noise_` が非 null なら `apply(obs, gps_rng_)`。`ExperimentResult` に各ベクタと `warnings_` を積んで返す。
- `run()` は 1 回実行を想定（設計決定 2）。内部ループは将来 `step()` 化できるよう独立した形に保つ。

- [x] **Step 1: 失敗するテストを書く**

`test/test_experiment_runner.cpp` を新規作成する。`test/CMakeLists.txt` に `test_experiment_runner` の 3 セット（`add_executable` / `target_link_libraries`（`robot_simulator_state_estimation_lib`, `GTest::gtest_main`）/ `add_test`）を、`test/.gitignore` に `!/test_experiment_runner.cpp` を、`include/robot_simulator_state_estimation/.gitignore` に `!/experiment_runner.hpp` を追記する。最低限次のテストを置く:

```cpp
// Deterministic trajectory + GPS observations (no noise, estimator off).
TEST(ExperimentRunnerTest, DeterministicTrajectoryAndObservations) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.01;
    config.simulation.duration = 0.5;
    config.control = rsse::Control{1.0, 0.0};  // v=1, w=0, theta=0
    config.initial_state = rsse::State::Zero();
    config.process_noise.enabled = false;
    config.sensors.gps.enabled = true;
    config.sensors.gps.period = 0.1;
    config.sensors.gps.noise.enabled = false;
    config.estimator.enabled = false;
    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();
    // 51 軌道点 (t=0..0.5)、x = t、y = theta = 0
    ASSERT_EQ(result.trajectory.size(), 51u);
    for (std::size_t k = 0; k < result.trajectory.size(); ++k) {
        EXPECT_NEAR(result.trajectory[k].state[0], k * 0.01, 1e-9);
        EXPECT_DOUBLE_EQ(result.trajectory[k].state[1], 0.0);
        EXPECT_DOUBLE_EQ(result.trajectory[k].state[2], 0.0);
    }
    // GPS は t=0,0.1,...,0.5 の 6 観測、値は真位置
    ASSERT_EQ(result.observations.size(), 6u);
    for (std::size_t i = 0; i < result.observations.size(); ++i) {
        EXPECT_NEAR(result.observations[i].time, i * 0.1, 1e-9);
        EXPECT_NEAR(result.observations[i].observation[0], i * 0.1, 1e-9);
        EXPECT_DOUBLE_EQ(result.observations[i].observation[1], 0.0);
    }
    EXPECT_TRUE(result.estimates.empty());
    EXPECT_TRUE(result.warnings.empty());
}

// Reproducibility: same config + seed -> identical results (RNG owned by runner).
TEST(ExperimentRunnerTest, ReproducibleWithSameSeed) {
    rsse::ExperimentConfig config;
    config.simulation.duration = 0.5;
    config.process_noise.enabled = true;
    config.sensors.gps.noise.enabled = true;
    config.estimator.enabled = true;
    rsse::ExperimentRunner r1(config);
    rsse::ExperimentRunner r2(config);
    const auto a = r1.run();
    const auto b = r2.run();
    ASSERT_EQ(a.trajectory.size(), b.trajectory.size());
    for (std::size_t k = 0; k < a.trajectory.size(); ++k) {
        EXPECT_TRUE(a.trajectory[k].state.isApprox(b.trajectory[k].state, 0.0));
    }
    ASSERT_EQ(a.observations.size(), b.observations.size());
    ASSERT_EQ(a.estimates.size(), b.estimates.size());
    // 観測・推定値も要素ごとに一致することを同様にアサートする
}

// Estimator tracks truth with a consistent model and exact observations.
TEST(ExperimentRunnerTest, EstimatorTracksTruth) {
    // GPS 有効・ノイズ無効、推定器有効（Q=0・R=0・P0 大きめ）。
    // 最終位置誤差が閾値以下、estimates.size() == n_steps + 1。
}

// GPS disabled + estimator on: runs without crash, no observations,
// finite dead-reckoning estimates.
TEST(ExperimentRunnerTest, GpsDisabledEstimatorOn) {
    // config.sensors.gps.enabled = false、推定器有効。
    // observations が空、estimates が有限値、クラッシュしないこと。
}

// Estimator disabled: estimates empty, trajectory/observations still produced.
TEST(ExperimentRunnerTest, EstimatorDisabled) { /* 軌道・観測は出る、推定値は空 */ }

// Partial r_x/r_y surfaces a warning in the result (plumbing to warnings_).
TEST(ExperimentRunnerTest, PartialRWarningSurfaced) {
    // 推定器有効、r_x のみ指定 -> result.warnings が非空。
}
```

`EstimatorTracksTruth` / `GpsDisabledEstimatorOn` / `EstimatorDisabled` / `PartialRWarningSurfaced` は具体的な値でアサートする（テストを書くときは正確な期待値を埋める）。

- [x] **Step 2: ビルドして RED を確認する**

Run: `cmake --preset debug && cmake --build --preset debug --parallel --target test_experiment_runner && ctest --preset debug -R test_experiment_runner`
Expected: コンパイルエラー（`experiment_runner.hpp` / `ExperimentRunner` 未定義）— valid な RED

- [x] **Step 3: `experiment_runner.hpp` に実装する**

上記実装方針どおり `ExperimentResult` と `ExperimentRunner` を header-only で実装する。`run()` のループは main.cpp:563-612 と同一順序・同一計算。RNG は `config.simulation.seed` で双方シード（挙動保存）。コピー・ムーブを `= delete`。doc comment に「`run()` は 1 回実行を想定。WebUI 用の `step()` / `reset()` は将来追加予定」と書く。

- [x] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_experiment_runner && ctest --preset debug -R test_experiment_runner`
Expected: PASS

- [x] **Step 5: AGENTS.md の test 一覧を更新する**

`AGENTS.md` の「`test/` — テスト（現状 …）」行に `test_experiment_runner` を追記する。

- [x] **Step 6: コミットする**

```bash
git add include/robot_simulator_state_estimation/experiment_runner.hpp \
        include/robot_simulator_state_estimation/.gitignore \
        test/test_experiment_runner.cpp test/CMakeLists.txt test/.gitignore AGENTS.md
git commit -m "[add] Add ExperimentRunner extracting the experiment loop from main."
```

### Task 3: `main.cpp` の配線し直しと回帰確認

**Files:**
- Modify: `source/main.cpp`

**Interfaces:**
- Consumes: `ExperimentRunner`・`ExperimentResult`（Task 2）、`write_csv` / `write_observation_csv` / `write_estimate_csv`（既存 `csv_writer.hpp`）
- Produces: CLI の挙動（引数・設定・CSV・サマリ・終了コード）は Task 2 前と同一

CLI 解析（main.cpp:96-512）と設定マージ／検証は変更しない。実験ループ部分（main.cpp:514-628）を runner 呼び出しに置き換える。

- [x] **Step 1: ベースラインを取得する（リファクタリング前）**

```bash
cmake --preset debug && cmake --build --preset debug --parallel
mkdir -p /tmp/opencode/baseline
# 主要経路をカバーする設定で出力を取り、ベースラインとして保存する（既定 seed=42 で決定論的）
B=/tmp/opencode/baseline
./build/debug/source/robot_simulator_state_estimation --duration 1 --output $B/traj.csv --gps-output $B/gps.csv
./build/debug/source/robot_simulator_state_estimation --estimator on --duration 2 --output $B/traj_est.csv --gps-output $B/gps_est.csv --estimator-output $B/est_est.csv
./build/debug/source/robot_simulator_state_estimation --process-noise on --duration 2 --output $B/traj_pn.csv --gps-output $B/gps_pn.csv
./build/debug/source/robot_simulator_state_estimation --process-noise on --estimator on --duration 2 --output $B/traj_both.csv --gps-output $B/gps_both.csv --estimator-output $B/est_both.csv
./build/debug/source/robot_simulator_state_estimation --estimator-type kf --estimator on --duration 2 --output $B/traj_kf.csv --gps-output $B/gps_kf.csv --estimator-output $B/est_kf.csv
```

- [x] **Step 2: `main.cpp` を配線し直す**

main.cpp:514-612（プロセスノイズ／GPS／推定器のセットアップ＋ループ）を次へ置き換える:

```cpp
rsse::ExperimentRunner runner(config);
const rsse::ExperimentResult result = runner.run();
for (const std::string& warning : result.warnings) {
    std::cerr << "Warning: " << warning << '\n';
}
```

CSV 書き出し（main.cpp:614-628）は `result.trajectory` / `result.observations` / `result.estimates` を使う。書き出し条件は既存と同一:
- 軌道: `config.output.write_csv`
- GPS: `config.sensors.gps.enabled && config.sensors.gps.output.write_csv`（既存の `gps_schedule &&` を `config.sensors.gps.enabled &&` に読み替え。GPS 有効時は常に観測が 1 件以上あるため等価）
- 推定値: `config.estimator.enabled && config.estimator.output.write_csv`（既存の `estimator &&` を読み替え）

サマリ（main.cpp:630-655）は `result` のサイズと `config` のフラグで従来と同一文本を出力する。`n_steps` は `static_cast<long>(result.trajectory.size()) - 1`（または `config` から再計算。いずれにせよ出力文本を同一に保つ）。GPS／推定器の有無判定は `config.sensors.gps.enabled` / `config.estimator.enabled` を使う。

不要になった include（`gps_sensor.hpp` / `noise_model.hpp` / `noisy_simulator.hpp` / `observation_schedule.hpp` / `process_noise.hpp` / `simulator.hpp` / `state_estimator.hpp` / `state_estimator_factory.hpp`）を削除し、`experiment_runner.hpp` を追加する。`config.hpp` / `csv_writer.hpp` / `type.hpp` は残す（main が引き続き参照する）。

- [x] **Step 3: ビルドする**

Run: `cmake --build --preset debug --parallel`
Expected: 成功（警告なし）

- [x] **Step 4: 回帰確認（ベースラインとの diff）＋手動検証**

```bash
# Step 1 と同一コマンドで出力を取り（出力先だけ /tmp/opencode/after に変える）、ベースラインと diff
A=/tmp/opencode/after; B=/tmp/opencode/baseline; mkdir -p $A
./build/debug/source/robot_simulator_state_estimation --duration 1 --output $A/traj.csv --gps-output $A/gps.csv
./build/debug/source/robot_simulator_state_estimation --estimator on --duration 2 --output $A/traj_est.csv --gps-output $A/gps_est.csv --estimator-output $A/est_est.csv
./build/debug/source/robot_simulator_state_estimation --process-noise on --duration 2 --output $A/traj_pn.csv --gps-output $A/gps_pn.csv
./build/debug/source/robot_simulator_state_estimation --process-noise on --estimator on --duration 2 --output $A/traj_both.csv --gps-output $A/gps_both.csv --estimator-output $A/est_both.csv
./build/debug/source/robot_simulator_state_estimation --estimator-type kf --estimator on --duration 2 --output $A/traj_kf.csv --gps-output $A/gps_kf.csv --estimator-output $A/est_kf.csv
for f in traj.csv gps.csv traj_est.csv gps_est.csv est_est.csv traj_pn.csv gps_pn.csv traj_both.csv gps_both.csv est_both.csv traj_kf.csv gps_kf.csv est_kf.csv; do
    diff $B/$f $A/$f && echo "OK $f" || echo "DIFF $f"
done

# 手動検証（既存 EKF 計画 Task 4 と同じ観点）
./build/debug/source/robot_simulator_state_estimation --estimator on --gps off --duration 2 --out none   # クラッシュしない
./build/debug/source/robot_simulator_state_estimation --estimator on --estimator-r-x 0.5 --duration 2 --out none 2>&1 | grep Warning  # 片方のみ指定で警告
./build/debug/source/robot_simulator_state_estimation --estimator-q-x -1 --out none; echo "exit=$?"  # 終了コード 1
```

全 CSV がベースラインと一致（`OK`）し、サマリ文本・終了コード・警告出力が従来と同一であることを確認する。

- [x] **Step 5: コミットする**

```bash
git add source/main.cpp
git commit -m "[update] Use ExperimentRunner in the CLI and remove the inline loop."
```
