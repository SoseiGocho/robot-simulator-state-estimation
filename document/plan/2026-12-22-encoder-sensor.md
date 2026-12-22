# ホイールエンコーダセンサー 実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。

**Goal:** 制御入力の車体座標系速度 (v, ω) を観測する `EncoderSensor` を追加し、`sensors.encoders` 設定・観測 CSV 出力・ExperimentRunner への組み込みまでを 1 縦通しで提供する。

**Architecture:** 既存 GPS と同じ「センサーは stateless・ノイズフリー、ノイズは外部の `NoiseModel` が後から付加、`ObservationSchedule` がサンプリング間隔を管理」のパターンを踏襲する。エンコーダ観測は制御入力そのもの（ユニサイクル・すべり無しの仮定。すべりはノイズに吸収される）なので `observe(const Control&)` を新設する。観測はログ専用とし、推定器への update には渡さない（オドメトリ融合は別計画）。ノイズの RNG ストリームは GPS と完全分離し、センサー間相関を発生させない。

**Tech Stack:** C++20, CMake (preset), Eigen3, nlohmann/json, GoogleTest

**Spec:** なし — 設計判断は本計画の Architecture 節と 2026-12-22 の「IMU / エンコーダ導入可能性」の議論に記録する（spec 無しの判断は暫定扱い）。

## Global Constraints

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）
- CMake 3.21 以上。必ず preset（debug / release）を使う。ビルド出力は `build/debug` / `build/release`
- テストは GoogleTest。実行ファイル 1 つにつき `add_test` 1 件。`GTest::gtest_main` をリンク
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）。新規ファイルは所有ディレクトリの `.gitignore` に `!/ファイル名` を追記する
- コミット形式 `[add]` / `[fix]` / `[update]` / `[remove]` + 英文（動詞原形・末尾ピリオド）
- `Observation` は `Eigen::Vector2d` 固定。`NoiseModel::apply` / `covariance()` は 2D 契約（`Matrix2d`）
- RNG は注入された `RngStreams` からのみ。ストリーム名はコンパイル時定数（`rng_stream_names`）。実行時文字列合成禁止（ADR 2026-12-19）
- センサーはノイズフリー・stateless。ノイズ付加は ExperimentRunner が外部で実施（GPS 既存慣習）

## Review Focus

- エンコーダ観測（速度）が推定器の update に漏れ込むと観測空間が不一致（位置 vs 速度）でフィルタが壊れる → Task 5 の「エンコーダ有効/無効で他出力が完全不変」テストが所有
- GPS とエンコーダのノイズが同一ストリームを共有するとセンサー間相関・描画順序依存が黙って再導入される → Task 2 のストリーム分離テスト + Task 5 の不变性テストが所有
- エンコーダは GPS と対称に既定有効（`enabled = true`）のため全 run で encoders.csv が生成される。既存出力（軌跡・GPS・推定）への干渉がないことは Task 5 の不变性テストが所有
- 不正なエンコーダ設定（period ≤ 0、負の sigma、未知/重複ノイズ種別）が通ると実行時例外や無意味なノイズになる → Task 3 の検証テストが所有
- エンコーダ CSV が既存の書式規約（ヘッダ・fixed 6 桁・開け失敗時の戻り値）から外れると下流ツールが壊れる → Task 4 のテストが所有

## File Structure

| ファイル | 責務 | 操作 |
|---|---|---|
| `include/robot_simulator_state_estimation/encoder_sensor.hpp` | `EncoderSensor`（header-only、GPS と同型） | 新規 |
| `include/robot_simulator_state_estimation/rng_streams.hpp` | エンコーダ用ストリーム名 6 定数 | 変更 |
| `include/robot_simulator_state_estimation/noise_model.hpp` | `NoiseStreamNames` + `create_noise_model` の 2 引数オーバーロード | 変更 |
| `include/robot_simulator_state_estimation/config.hpp` | `EncoderSensorConfig`、`SensorsConfig::encoders`、スキーマコメント | 変更 |
| `library/config.cpp` | `parse_encoders`、`parse_sensors` 許可キー、`validate_experiment_config` のエンコーダ節 | 変更 |
| `include/robot_simulator_state_estimation/csv_writer.hpp` / `library/csv_writer.cpp` | `EncoderSample` + `write_encoder_csv` | 変更 |
| `include/robot_simulator_state_estimation/experiment_runner.hpp` | `ExperimentResult::encoder_observations`、runner 配線 | 変更 |
| `source/main.cpp` | encoders.csv 書き出し + サマリ行 + `--encoders <on|off>` フラグ | 変更 |
| `test/test_encoder_sensor.cpp` | センサー単体テスト | 新規 |
| `test/test_noise_model.cpp` / `test_config.cpp` / `test_csv_writer.cpp` / `test_experiment_runner.cpp` | 各層の追加テスト | 変更 |
| `test/CMakeLists.txt` / `test/.gitignore` / `include/robot_simulator_state_estimation/.gitignore` | 新規ファイルの登録 | 変更 |

**スコープ外（別途）:** `script/run_experiment.py` への反映、推定器のオドメトリ融合、すべりモデル、IMU。CLI はマスタスイッチ `--encoders <on|off>`（GPS の `--gps <on|off>` と同形式・既定 on）のみを Task 5 で追加する（微細な `--encoders-*` フラグは JSON 設定でカバーするため追加しない）。

---

### Task 1: EncoderSensor クラス

**Files:**
- Create: `include/robot_simulator_state_estimation/encoder_sensor.hpp`
- Create: `test/test_encoder_sensor.cpp`
- Modify: `test/CMakeLists.txt`（`add_executable` / `target_link_libraries` / `add_test` を既存エントリ同形式で追加）
- Modify: `test/.gitignore`（`!/test_encoder_sensor.cpp`）
- Modify: `include/robot_simulator_state_estimation/.gitignore`（`!/encoder_sensor.hpp`）

**Interfaces:**
- Consumes: `Control` / `Observation`（`type.hpp`）
- Produces: `class EncoderSensor`、`Observation observe(const Control& control) const`（Task 5 が使用）

- [ ] **Step 1: 失敗するテストを書く**

`test/test_gps_sensor.cpp` と同じスタイル（`namespace rsse = robot_simulator_state_estimation;`、コメント付き TEST）で `test/test_encoder_sensor.cpp` を作成:

```cpp
// The observation is the commanded body-frame velocity (the sensor adds no noise).
TEST(EncoderSensorTest, ObservationMatchesControl) {
    rsse::EncoderSensor sensor;
    const rsse::Observation obs = sensor.observe(rsse::Control{1.0, 0.2});
    EXPECT_DOUBLE_EQ(obs[0], 1.0);
    EXPECT_DOUBLE_EQ(obs[1], 0.2);
}

// Negative and zero controls are handled exactly.
TEST(EncoderSensorTest, ObservationHandlesNegativeAndZeroControl) {
    rsse::EncoderSensor sensor;
    const rsse::Observation neg = sensor.observe(rsse::Control{-0.75, -2.5});
    EXPECT_DOUBLE_EQ(neg[0], -0.75);
    EXPECT_DOUBLE_EQ(neg[1], -2.5);
    const rsse::Observation zero = sensor.observe(rsse::Control{0.0, 0.0});
    EXPECT_DOUBLE_EQ(zero[0], 0.0);
    EXPECT_DOUBLE_EQ(zero[1], 0.0);
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --preset debug && cmake --build --preset debug --parallel --target test_encoder_sensor && ctest --preset debug -R test_encoder_sensor`
Expected: `encoder_sensor.hpp` 未作成のためコンパイルエラー（valid な RED）

- [ ] **Step 3: `include/robot_simulator_state_estimation/encoder_sensor.hpp` を実装する**

`gps_sensor.hpp` と同じ header-only 構造。クラスコメントに「観測は指令車体速度 (v, ω)。ユニサイクル・すべり無しではエンコーダ読値 = 制御入力そのもの。すべりは外部ノイズで表現する。state は観測に影響しない（エンコーダは姿勢を測らない）」ことを書く。

```cpp
class EncoderSensor {
public:
    // Returns the commanded body-frame velocity (v, omega) for `control`.
    Observation observe(const Control& control) const;
};
```

本体は `obs[0] = control[0]; obs[1] = control[1];`（GPS と同型）。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_encoder_sensor && ctest --preset debug -R test_encoder_sensor`
Expected: PASS（2 テスト）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/encoder_sensor.hpp \
        include/robot_simulator_state_estimation/.gitignore \
        test/test_encoder_sensor.cpp test/CMakeLists.txt test/.gitignore
git commit -m "[add] Add EncoderSensor observing commanded wheel velocities."
```

### Task 2: エンコーダ用 RNG ストリーム名と create_noise_model オーバーロード

**Files:**
- Modify: `include/robot_simulator_state_estimation/rng_streams.hpp`
- Modify: `include/robot_simulator_state_estimation/noise_model.hpp`
- Test: `test/test_noise_model.cpp`（末尾の `--- create_noise_model ---` 節に追加）

**Interfaces:**
- Consumes: 既存 `NoiseConfig`、`GaussianNoise` / `UniformNoise` / `SpikeNoise` / `CompositeNoise`、`RngStreams`
- Produces: `rng_stream_names::encoder_gaussian_x` 等の 6 定数、`struct NoiseStreamNames`、`gps_noise_stream_names` / `encoder_noise_stream_names` 定数、`create_noise_model(const NoiseConfig&, const NoiseStreamNames&)`（Task 5 が使用）

- [ ] **Step 1: 失敗するテストを書く**

`test/test_noise_model.cpp` の既存 `create_noise_model` テストと同じスタイルで追加:

```cpp
// The two-argument overload draws from the streams it is given: the same
// config under GPS vs encoder names yields different realizations.
TEST(NoiseModelFactoryTest, OverloadDrawsFromGivenStreams) {
    const rsse::NoiseConfig config;  // gaussian, sigma 0.1 (defaults)
    const rsse::Observation clean{0.0, 0.0};
    rsse::RngStreams a(42);
    rsse::RngStreams b(42);
    const rsse::Observation gps_obs =
        rsse::create_noise_model(config, rsse::gps_noise_stream_names)->apply(clean, a);
    const rsse::Observation enc_obs =
        rsse::create_noise_model(config, rsse::encoder_noise_stream_names)->apply(clean, b);
    EXPECT_FALSE(gps_obs.isApprox(enc_obs, 0.0));
}

// The one-argument factory keeps its GPS behaviour exactly.
TEST(NoiseModelFactoryTest, OneArgEqualsGpsStreams) {
    const rsse::NoiseConfig config;
    const rsse::Observation clean{1.0, -1.0};
    rsse::RngStreams a(42);
    rsse::RngStreams b(42);
    const rsse::Observation one_arg = rsse::create_noise_model(config)->apply(clean, a);
    const rsse::Observation gps =
        rsse::create_noise_model(config, rsse::gps_noise_stream_names)->apply(clean, b);
    EXPECT_TRUE(one_arg.isApprox(gps, 0.0));
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_noise_model && ctest --preset debug -R test_noise_model`
Expected: `NoiseStreamNames` / 新定数未定義のためコンパイルエラー（valid な RED）

- [ ] **Step 3: ストリーム名とオーバーロードを実装する**

1. `rng_streams.hpp` の `rng_stream_names` に GPS と同じ形式で 6 定数を追加:
   `encoder_gaussian_x = "sensor.encoders.noise.gaussian.x"`、`encoder_gaussian_y`、`encoder_uniform_x/y`、`encoder_spike_x/y`（軸・種別は GPS と対称）。
2. `noise_model.hpp` に構造体と定数セットを追加:

```cpp
// Full names of the per-axis RNG streams a noise model draws from. Each
// sensor type has its own compile-time set so two sensors never share a
// stream (ADR 2026-12-19).
struct NoiseStreamNames {
    std::string_view gaussian_x;
    std::string_view gaussian_y;
    std::string_view uniform_x;
    std::string_view uniform_y;
    std::string_view spike_x;
    std::string_view spike_y;
};

inline constexpr NoiseStreamNames gps_noise_stream_names{
    rng_stream_names::gps_gaussian_x, rng_stream_names::gps_gaussian_y,
    rng_stream_names::gps_uniform_x, rng_stream_names::gps_uniform_y,
    rng_stream_names::gps_spike_x, rng_stream_names::gps_spike_y};

inline constexpr NoiseStreamNames encoder_noise_stream_names{
    rng_stream_names::encoder_gaussian_x, rng_stream_names::encoder_gaussian_y,
    rng_stream_names::encoder_uniform_x, rng_stream_names::encoder_uniform_y,
    rng_stream_names::encoder_spike_x, rng_stream_names::encoder_spike_y};
```

3. 既存 `create_noise_model(const NoiseConfig&)` の本体を 2 引数版 `create_noise_model(const NoiseConfig&, const NoiseStreamNames&)` に移し、type 分岐内のハードコード GPS 定数を `names.*` に置き換える。1 引数版は `gps_noise_stream_names` で 2 引数版へ委譲する inline ラッパーとして残す（既存呼び出し・テストは無変更）。検証ロジック（空・重複・未知 type の `std::invalid_argument`）はそのまま。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS（既存 test_noise_model 含む全テスト。1 引数版の既存挙動不変を確認）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/rng_streams.hpp \
        include/robot_simulator_state_estimation/noise_model.hpp \
        test/test_noise_model.cpp
git commit -m "[add] Add per-sensor noise stream names and create_noise_model overload."
```

### Task 3: sensors.encoders 設定（構造体・パース・検証）

**Files:**
- Modify: `include/robot_simulator_state_estimation/config.hpp`
- Modify: `library/config.cpp`
- Modify: `include/robot_simulator_state_estimation/type.hpp`（`NoiseConfig` のコメントのみ）
- Test: `test/test_config.cpp`

**Interfaces:**
- Consumes: 既存 `NoiseConfig` / `OutputConfig`、`parse_noise` / `parse_output_object` / `reject_unknown_keys` / `read_optional_*`（`config.cpp` 内既存ヘルパ）
- Produces: `struct EncoderSensorConfig { bool enabled = true; double period = 0.1; NoiseConfig noise; OutputConfig output{true, "encoders.csv"}; }`、`SensorsConfig::encoders`（Task 5 が使用。既定有効は GPS と対称）

- [ ] **Step 1: 失敗するテストを書く**

`test/test_config.cpp` の既存 GPS セクションテスト（`SensorsGps...` 系、R"(...)" リテラル使用）と同じスタイルで追加:

```cpp
// Encoder section absent: enabled by default, like GPS.
TEST(ExperimentConfigTest, EncoderSensorDefaultsWhenSectionAbsent) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json("{}", config, error)) << error;
    EXPECT_TRUE(config.sensors.encoders.enabled);
    EXPECT_DOUBLE_EQ(config.sensors.encoders.period, 0.1);
    EXPECT_TRUE(config.sensors.encoders.noise.enabled);
    EXPECT_EQ(config.sensors.encoders.noise.types, (std::vector<std::string>{"gaussian"}));
    EXPECT_TRUE(config.sensors.encoders.output.write_csv);
    EXPECT_EQ(config.sensors.encoders.output.path, "encoders.csv");
}

// An explicit encoder section parses every field.
TEST(ExperimentConfigTest, ParsesExplicitEncoderSection) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
        R"({"sensors": {"encoders": {"enabled": false, "period": 0.05,
           "noise": {"enabled": false, "types": ["uniform"], "range": 0.05},
           "output": {"format": "none", "path": "enc.csv"}}}})", config, error)) << error;
    EXPECT_FALSE(config.sensors.encoders.enabled);
    EXPECT_DOUBLE_EQ(config.sensors.encoders.period, 0.05);
    EXPECT_FALSE(config.sensors.encoders.noise.enabled);
    EXPECT_EQ(config.sensors.encoders.noise.types, (std::vector<std::string>{"uniform"}));
    EXPECT_DOUBLE_EQ(config.sensors.encoders.noise.range, 0.05);
    EXPECT_FALSE(config.sensors.encoders.output.write_csv);
    EXPECT_EQ(config.sensors.encoders.output.path, "enc.csv");
}

// Unknown keys are rejected at both the section and the noise level.
TEST(ExperimentConfigTest, RejectsUnknownEncoderKeys) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"encoders": {"nooze": true}}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"encoders": {"noise": {"typ": "gaussian"}}}})", config, error));
}

// validate_experiment_config applies the GPS rules to the encoder section.
TEST(ExperimentConfigTest, ValidatesEncoderSensorSettings) {
    rsse::ExperimentConfig config;
    std::string error;
    config.sensors.encoders.enabled = true;
    config.sensors.encoders.period = 0.0;  // must be > 0
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.encoders.period = 0.1;
    config.sensors.encoders.noise.sigma = -1.0;  // must be >= 0
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.encoders.noise.sigma = 0.1;
    config.sensors.encoders.noise.types = {"bogus"};  // unknown type
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.encoders.noise.types = {"gaussian", "gaussian"};  // duplicate
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.encoders.noise.types = {"gaussian"};
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_config && ctest --preset debug -R test_config`
Expected: `sensors.encoders` 未対応（未知キー拒否・メンバ不在）のためコンパイルエラーまたは FAIL（valid な RED）

- [ ] **Step 3: 設定構造体・パース・検証を実装する**

1. `config.hpp`: `GpsSensorConfig` の直後に `EncoderSensorConfig` を追加（既定値は上記 Interfaces 通り。`enabled = true` は「GPS と対称に既定有効」とコメントに書く）。`SensorsConfig` に `EncoderSensorConfig encoders;` を追加し、既存コメント「More sensor types (e.g. IMU, encoders)...」を現実に合わせて更新。`parse_experiment_config_json` のスキーマコメントの `"sensors"` 内に `"encoders"` ブロック（gps と同形、単位は「sigma/range/spike_sigma は観測単位: v は [m/s]、omega は [rad/s]」と明記）を追記。
2. `type.hpp`: `NoiseConfig` のコメントに 1 行追加 — 単位はセンサーの観測単位に従う（GPS: [m]、encoders: v [m/s] / omega [rad/s]）。
3. `config.cpp`: `parse_gps` と完全対の `parse_encoders` を追加（`require_object` のプレフィックスは `"'sensors.encoders'"`、許可キーは `{"enabled", "period", "noise", "output"}`、`parse_noise` / `parse_output_object` はそのまま再利用）。`parse_sensors` の許可キーを `{"gps", "encoders"}` にし、`encoders` の分岐を追加。`validate_experiment_config` の GPS 節（`config.cpp:596-631`）と対になるエンコーダ節を `sensors.encoders.*` のエラーメッセージで追加（period > 0、sigma/range/spike_sigma >= 0、spike_probability ∈ [0,1]、types 非空・既知・重複なし）。GPS 節はリファクタせず複製する（既存エラーメッセージ・テストを壊さないため）。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS（全テスト）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/config.hpp \
        include/robot_simulator_state_estimation/type.hpp \
        library/config.cpp test/test_config.cpp
git commit -m "[add] Add sensors.encoders configuration parsing and validation."
```

### Task 4: EncoderSample と write_encoder_csv

**Files:**
- Modify: `include/robot_simulator_state_estimation/csv_writer.hpp`
- Modify: `library/csv_writer.cpp`
- Test: `test/test_csv_writer.cpp`

**Interfaces:**
- Consumes: `Observation`（`type.hpp`）
- Produces: `struct EncoderSample { double time; Observation observation; }`、`bool write_encoder_csv(const std::string& path, const std::vector<EncoderSample>& samples)`（Task 5 が使用）

- [ ] **Step 1: 失敗するテストを書く**

`test/test_csv_writer.cpp` の `WritesObservationsAndReopens` と同じスタイル（一時ファイル・末尾 `std::remove`）で追加:

```cpp
TEST(CsvWriterTest, WritesEncoderSamplesAndReopens) {
    const std::string path = "test_csv_writer_encoders.csv";
    const std::vector<rsse::EncoderSample> samples = {
        {0.0, rsse::Observation{1.0, 0.2}},
        {0.1, rsse::Observation{1.0, 0.2}},
    };
    ASSERT_TRUE(rsse::write_encoder_csv(path, samples));
    std::ifstream ifs(path);
    ASSERT_TRUE(static_cast<bool>(ifs)) << "cannot reopen " << path;
    std::string header;
    ASSERT_TRUE(std::getline(ifs, header));
    EXPECT_EQ(header, "time,obs_v,obs_omega");
    std::string first_row;
    ASSERT_TRUE(std::getline(ifs, first_row));
    EXPECT_EQ(first_row, "0.000000,1.000000,0.200000");
    long data_lines = 1;  // first_row already consumed
    std::string line;
    while (std::getline(ifs, line)) {
        if (!line.empty()) ++data_lines;
    }
    EXPECT_EQ(data_lines, static_cast<long>(samples.size()));
    std::remove(path.c_str());
}

TEST(CsvWriterTest, WritesHeaderOnlyForEmptyEncoderSamples) {
    const std::string path = "test_csv_writer_empty_encoders.csv";
    ASSERT_TRUE(rsse::write_encoder_csv(path, {}));
    // ヘッダのみ "time,obs_v,obs_omega"、データ行 0（空テストは既存と同型）
    std::remove(path.c_str());
}

TEST(CsvWriterTest, EncoderWriteFailsForUnopenablePath) {
    EXPECT_FALSE(rsse::write_encoder_csv("test_csv_writer_missing_dir/output.csv", {}));
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_csv_writer && ctest --preset debug -R test_csv_writer`
Expected: `EncoderSample` / `write_encoder_csv` 未定義のためコンパイルエラー（valid な RED）

- [ ] **Step 3: 実装する**

`csv_writer.hpp` に `EncoderSample`（コメント: 「the simulation time and the observed wheel velocities (v [m/s], omega [rad/s])」。2 成分目は `Observation` を再利用 — 次元が一致し、新規ベクタ型は不要）と `write_encoder_csv` 宣言を追加。`csv_writer.cpp` に `write_observation_csv`（`csv_writer.cpp:28-44`）と同一のエラー処理・`std::fixed << std::setprecision(6)`・戻り値規約で実装を追加。ヘッダは `"time,obs_v,obs_omega\n"`。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_csv_writer && ctest --preset debug -R test_csv_writer`
Expected: PASS

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/csv_writer.hpp \
        library/csv_writer.cpp test/test_csv_writer.cpp
git commit -m "[add] Add encoder observation CSV writer."
```

### Task 5: ExperimentRunner と CLI への組み込み

**Files:**
- Modify: `include/robot_simulator_state_estimation/experiment_runner.hpp`
- Modify: `source/main.cpp`
- Modify: `AGENTS.md`（テスト一覧に `test_encoder_sensor` を追記）
- Test: `test/test_experiment_runner.cpp`

**Interfaces:**
- Consumes: Task 1 `EncoderSensor::observe(const Control&)`、Task 2 `create_noise_model(config, encoder_noise_stream_names)`、Task 3 `config.sensors.encoders`、Task 4 `EncoderSample` / `write_encoder_csv`
- Produces: `ExperimentResult::encoder_observations`（`std::vector<EncoderSample>`）

- [ ] **Step 1: 失敗するテストを書く**

`test/test_experiment_runner.cpp` の既存スタイル（config 直接構築・コメント付き）で追加:

```cpp
// Encoder enabled, noise off: samples at schedule boundaries, values == control.
TEST(ExperimentRunnerTest, EncoderObservationsRecordedOnSchedule) {
    rsse::ExperimentConfig config;
    config.simulation.dt = 0.01;
    config.simulation.duration = 0.5;
    config.control = rsse::Control{1.0, 0.2};
    config.process_noise.enabled = false;
    config.sensors.gps.enabled = false;
    config.sensors.encoders.enabled = true;
    config.sensors.encoders.period = 0.1;
    config.sensors.encoders.noise.enabled = false;
    config.estimator.enabled = false;
    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();
    // t = 0, 0.1, ..., 0.5 の 6 観測、値は制御入力そのもの
    ASSERT_EQ(result.encoder_observations.size(), 6u);
    for (std::size_t i = 0; i < result.encoder_observations.size(); ++i) {
        EXPECT_NEAR(result.encoder_observations[i].time, i * 0.1, 1e-9);
        EXPECT_DOUBLE_EQ(result.encoder_observations[i].observation[0], 1.0);
        EXPECT_DOUBLE_EQ(result.encoder_observations[i].observation[1], 0.2);
    }
    EXPECT_TRUE(result.observations.empty());
}

// Default config: the encoder is enabled by default (like GPS) and records.
TEST(ExperimentRunnerTest, EncoderEnabledByDefault) {
    rsse::ExperimentConfig config;  // sensors.encoders.enabled == true
    config.simulation.duration = 0.5;
    config.process_noise.enabled = false;
    config.sensors.gps.noise.enabled = false;
    rsse::ExperimentRunner runner(config);
    const rsse::ExperimentResult result = runner.run();
    // 既定 period=0.1・duration=0.5 → t = 0, 0.1, ..., 0.5 の 6 観測。
    // エンコーダノイズは既定有効なので値は制御入力のままではない（時刻のみ検証）。
    ASSERT_EQ(result.encoder_observations.size(), 6u);
    for (std::size_t i = 0; i < result.encoder_observations.size(); ++i) {
        EXPECT_NEAR(result.encoder_observations[i].time, i * 0.1, 1e-9);
    }
}

// Enabling the encoder changes nothing else: same seed, GPS noise on in both
// runs. Trajectory, GPS observations and estimates must be element-wise
// identical (stream independence + log-only recording), while the encoder
// samples carry noise (differ from the clean control).
TEST(ExperimentRunnerTest, EncoderLoggingDoesNotAffectOtherOutputs) {
    auto make_config = [](bool encoders) {
        rsse::ExperimentConfig config;
        config.simulation.dt = 0.01;
        config.simulation.duration = 0.5;
        config.control = rsse::Control{1.0, 0.2};
        config.process_noise.enabled = false;
        config.sensors.gps.enabled = true;
        config.sensors.gps.period = 0.1;
        config.sensors.gps.noise.enabled = true;
        config.sensors.encoders.enabled = encoders;
        config.sensors.encoders.period = 0.1;
        config.sensors.encoders.noise.enabled = true;
        config.estimator.enabled = true;
        return config;
    };
    rsse::ExperimentRunner off(make_config(false));
    rsse::ExperimentRunner on(make_config(true));
    const auto a = off.run();
    const auto b = on.run();
    ASSERT_EQ(a.trajectory.size(), b.trajectory.size());
    for (std::size_t k = 0; k < a.trajectory.size(); ++k) {
        EXPECT_TRUE(a.trajectory[k].state.isApprox(b.trajectory[k].state, 0.0));
    }
    ASSERT_EQ(a.observations.size(), b.observations.size());
    for (std::size_t i = 0; i < a.observations.size(); ++i) {
        EXPECT_TRUE(a.observations[i].observation.isApprox(b.observations[i].observation, 0.0));
    }
    ASSERT_EQ(a.estimates.size(), b.estimates.size());
    for (std::size_t k = 0; k < a.estimates.size(); ++k) {
        EXPECT_TRUE(a.estimates[k].estimate.isApprox(b.estimates[k].estimate, 0.0));
    }
    ASSERT_EQ(b.encoder_observations.size(), 6u);
    for (const auto& sample : b.encoder_observations) {
        EXPECT_FALSE(sample.observation.isApprox(rsse::Observation{1.0, 0.2}, 0.0));
    }
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_experiment_runner && ctest --preset debug -R test_experiment_runner`
Expected: `encoder_observations` 未定義のためコンパイルエラー（valid な RED）

- [ ] **Step 3: runner と main.cpp を実装する**

1. `experiment_runner.hpp`:
   - `ExperimentResult` に `std::vector<EncoderSample> encoder_observations;` を `observations` の直後に追加。
   - メンバに `std::unique_ptr<NoiseModel> encoder_noise_;`、`std::unique_ptr<ObservationSchedule> encoder_schedule_;`、`EncoderSensor encoder_sensor_;` を `gps_sensor_` の直後に追加（宣言順は gps の群の直後。`rng_streams_` より後である既存制約は満たされる）。
   - 構築イニシャライザ: `encoder_noise_` は `config.sensors.encoders.enabled && config.sensors.encoders.noise.enabled ? create_noise_model(config.sensors.encoders.noise, encoder_noise_stream_names) : nullptr`、`encoder_schedule_` は `config.sensors.encoders.enabled ? std::make_unique<ObservationSchedule>(config.sensors.encoders.period) : nullptr`。
   - `run()` に GPS と対の `compute_encoder_observation` ラムダを追加（`encoder_sensor_.observe(config_.control)` → `encoder_noise_` が非 null なら `apply(obs, rng_streams_)`）。t = 0 の GPS 記録ブロックとループ内の GPS 記録ブロックと対の位置で、`encoder_schedule_->due(...)` のとき `result.encoder_observations.push_back({time, obs})`。**`estimator_->update()` には渡さない**（ログ専用。コメントに「encoder observations are velocity-space and must not be fed to the position-space estimator update」と書く）。
   - `#include "robot_simulator_state_estimation/encoder_sensor.hpp"` を追加。
2. `source/main.cpp`: GPS の CSV 書き出しブロック（`main.cpp:581-585` 近辺）と対になるエンコーダブロックを追加 — `if (config.sensors.encoders.enabled && config.sensors.encoders.output.write_csv)` で `write_encoder_csv(config.sensors.encoders.output.path, result.encoder_observations)`、失敗時は GPS と同じエラー処理。サマリ出力（`main.cpp:614` 近辺の GPS 行）と対のエンコーダ行を追加。CLI マスタスイッチ `--encoders <on|off>`（既定 on）を `--gps <on|off>`（usage `main.cpp:42`・パース・適用と対の位置）に倣って追加し、`config.sensors.encoders.enabled` に反映する。
3. `AGENTS.md` のテスト一覧（`test/` 行）に `test_encoder_sensor` を追記。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS（全テスト）

- [ ] **Step 5: CLI 動作 smoke テスト**

Run:
```bash
cat > /tmp/encoder_smoke.json <<'EOF'
{
  "simulator": {"duration": 0.5, "dt": 0.01},
  "sensors": {
    "gps": {"enabled": false},
    "encoders": {"enabled": true, "period": 0.1, "noise": {"enabled": false}}
  }
}
EOF
cd /tmp && /mnt/d/Developments/NumericalCalculation/robot_simulator_state_estimation/build/debug/bin/robot_simulator_state_estimation --config /tmp/encoder_smoke.json
head -3 encoders.csv
# CLI フラグは設定ファイルより優先される（AGENTS.md）: --encoders off で書き出し抑止
rm -f encoders.csv
/mnt/d/Developments/NumericalCalculation/robot_simulator_state_estimation/build/debug/bin/robot_simulator_state_estimation --config /tmp/encoder_smoke.json --encoders off
test ! -f encoders.csv && echo "OK: --encoders off suppressed encoders.csv"
```
Expected: `encoders.csv` が作成され、ヘッダ `time,obs_v,obs_omega` + 6 行（値は `1.000000,0.200000`。既定制御 v=1.0, w=0.2）。`--encoders off` 再実行では `encoders.csv` が生成されず `OK: ...` と表示される。確認後 `/tmp/encoder_smoke.json` / `encoders.csv` ほか生成ファイルは削除してよい。

- [ ] **Step 6: コミットする**

```bash
git add include/robot_simulator_state_estimation/experiment_runner.hpp \
        source/main.cpp test/test_experiment_runner.cpp AGENTS.md
git commit -m "[update] Wire the encoder sensor into the experiment runner and CLI output."
```

---

## 完了条件

- `cmake --preset debug && cmake --build --preset debug --parallel && ctest --preset debug` が全パス（release preset でも同様に確認）
- `sensors.encoders` を指定した JSON 設定で CLI 実行し `encoders.csv` が生成される（Task 5 Step 5）
- 既存の GPS / 推定器の出力はエンコーダ有効/無効に関わらず不変（Task 5 の不变性テスト）