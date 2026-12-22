# ホイールエンコーダセンサー（チック観測）実装計画

> **For agentic workers:** 本計画はタスクごとに `executing-plans`（inline）または `subagent-driven-development` で実装する。各ステップはチェックボックス（`- [ ]`）で進捗を追跡する。
>
> **注意:** 本計画は 2026-12-22 の旧「エンコーダは指令速度 (v, ω) を直接観測する」設計を置き換える。観測対象は制御入力ではなく、真値の軌跡運動から復元した車輪チック増分 `(ΔC_L, ΔC_R)` である（ADR `2026-12-22-encoder-odometry.md` 参照）。

**Goal:** 真値の軌跡運動から車輪チック増分 `(ΔC_L, ΔC_R)` を量子化付きで観測する `EncoderSensor` を追加し、`robot` 設定・`sensors.encoders` 設定・観測 CSV 出力・ExperimentRunner/CLI への組み込みまでを 1 縦通しで提供する。推定器は触らない（オドメトリ融合は別計画 `2026-12-22-encoder-odometry.md`）。

**Architecture:** エンコーダは stateful（直近の真値 state を保持）で、観測のたびに pose 変化から差動駆動モデルで車輪変位を復元し、チック数に量子化（`std::round`、±0.5 count）する。ロボットパラメータ `(r, b, N)` は新設のトップレベル `robot` 設定節に置き、エンコーダ有効時に `EncoderSensor` が使用する。観測はログ専用（推定器の `update` には渡さない）。ノイズは量子化のみ。加算ノイズ・すべりは保留のため RNG ストリーム / `NoiseModel` は持たない。

**Tech Stack:** C++20, CMake (preset), Eigen3, nlohmann/json, GoogleTest

**Spec:** `document/architecture_decision_record/2026-12-22-encoder-odometry.md`（エンコーダ観測内容＝真値軌跡運動からのチック＋量子化の決定を含む。センサー実装の詳細は本計画）

## Global Constraints

- C++20 のみ。`CMAKE_CXX_EXTENSIONS OFF`（`-std=gnu++20` ではない）
- CMake 3.21 以上。必ず preset（debug / release）を使う。ビルド出力は `build/debug` / `build/release`
- テストは GoogleTest。実行ファイル 1 つにつき `add_test` 1 件。`GTest::gtest_main` をリンク
- 各ディレクトリはホワイトリスト方式 `.gitignore`（`*` + `!/ファイル名`）。新規ファイルは所有ディレクトリの `.gitignore` に `!/ファイル名` を追記する
- コミット形式 `[add]` / `[fix]` / `[update]` / `[remove]` + 英文（動詞原形・末尾ピリオド）
- `Observation` は `Eigen::Vector2d` 固定。チック `(ΔC_L, ΔC_R)` は 2D に収まるが単位は count（GPS のメートルと異なる）
- GPS は「センサーは stateless・ノイズフリー」だが、エンコーダは増分を時間とともに蓄積するため stateful（直近 state を保持）。ノイズは量子化のみで RNG は不使用
- ロボットパラメータ既定値: `wheel_radius = 0.05` [m]、`track_width = 0.30` [m]、`counts_per_revolution = 500` [counts/rev]。エンコーダ周期既定値 `period = 0.02` [s]（50 Hz）

## Review Focus

- エンコーダ観測（チック）が推定器の `update` に漏れ込むと観測空間が不一致（位置 vs チック）でフィルタが壊れる → Task 4 の「エンコーダ有効/無効で軌跡・GPS・推定器出力が完全不変」テストが所有
- ロボットパラメータの不正値（`r ≤ 0`、`b ≤ 0`、`N ≤ 0`）が通るとチック変換の除算・変換が壊れる → Task 1 の検証テストが所有
- 量子化の丸め（`std::round`、境界 .5 は 0 から遠ざかる方向）が誤ると別計画のオドメトリ再構成がずれる → Task 2 の丸めテストが所有
- エンコーダ CSV が既存の書式規約（ヘッダ・開け失敗時の戻り値）から外れると下流ツールが壊れる → Task 3 のテストが所有
- エンコーダは既定有効のため全 run で `encoders.csv` が生成される。既存出力（軌跡・GPS・推定）への干渉がないことは Task 4 の不変性テストが所有

## File Structure

| ファイル | 責務 | 操作 |
|---|---|---|
| `include/robot_simulator_state_estimation/config.hpp` | `RobotConfig`、`EncoderSensorConfig`、`SensorsConfig::encoders`、`ExperimentConfig::robot`、スキーマコメント | 変更 |
| `library/config.cpp` | `parse_robot`、`parse_encoders`、`parse_sensors` / トップレベル許可キー、検証 | 変更 |
| `include/robot_simulator_state_estimation/encoder_sensor.hpp` | `EncoderSensor`（header-only、stateful） | 新規 |
| `include/robot_simulator_state_estimation/csv_writer.hpp` / `library/csv_writer.cpp` | `EncoderSample` + `write_encoder_csv` | 変更 |
| `include/robot_simulator_state_estimation/experiment_runner.hpp` | `ExperimentResult::encoder_observations`、runner 配線 | 変更 |
| `source/main.cpp` | encoders.csv 書き出し + エンコーダ/robot の完全 CLI フラグ群（`--encoders*`・`--robot-*`） | 変更 |
| `test/test_encoder_sensor.cpp` | センサー単体テスト | 新規 |
| `test/test_config.cpp` / `test_csv_writer.cpp` / `test_experiment_runner.cpp` | 各層の追加テスト | 変更 |
| `test/CMakeLists.txt` / `test/.gitignore` / `include/robot_simulator_state_estimation/.gitignore` | 新規ファイルの登録 | 変更 |

**スコープ外（別途）:** オドメトリ融合（別計画 `2026-12-22-encoder-odometry.md`）、`script/run_experiment.py` への反映、加算ノイズ・すべりモデル、IMU。CLI は GPS と同パターンでエンコーダおよびロボットパラメータの微細フラグ一式（`--encoders` / `--encoders-period` / `--encoders-out` / `--encoders-output` / `--robot-wheel-radius` / `--robot-track-width` / `--robot-counts-per-revolution`）を追加する（詳細は Task 4）。

---

### Task 1: robot / sensors.encoders 設定（構造体・パース・検証）

**Files:**
- Modify: `include/robot_simulator_state_estimation/config.hpp`
- Modify: `library/config.cpp`
- Test: `test/test_config.cpp`

**Interfaces:**
- Consumes: 既存 `OutputConfig`、`parse_output_object` / `reject_unknown_keys` / `read_optional_*`（`config.cpp` 内既存ヘルパ）
- Produces: `struct RobotConfig { double wheel_radius = 0.05; double track_width = 0.30; double counts_per_revolution = 500; }`、`struct EncoderSensorConfig { bool enabled = true; double period = 0.02; OutputConfig output{true, "encoders.csv"}; }`、`SensorsConfig::encoders`、`ExperimentConfig::robot`（Task 2 / Task 4 が使用）

- [ ] **Step 1: 失敗するテストを書く**

`test/test_config.cpp` の既存 GPS セクションテスト（`SensorsGps...` 系、R"(...)" リテラル使用）と同じスタイルで追加:

```cpp
// Robot section absent: defaults are used.
TEST(ExperimentConfigTest, RobotDefaultsWhenSectionAbsent) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json("{}", config, error)) << error;
    EXPECT_DOUBLE_EQ(config.robot.wheel_radius, 0.05);
    EXPECT_DOUBLE_EQ(config.robot.track_width, 0.30);
    EXPECT_DOUBLE_EQ(config.robot.counts_per_revolution, 500);
}

// Encoder section absent: enabled by default at 50 Hz, like GPS.
TEST(ExperimentConfigTest, EncoderSensorDefaultsWhenSectionAbsent) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json("{}", config, error)) << error;
    EXPECT_TRUE(config.sensors.encoders.enabled);
    EXPECT_DOUBLE_EQ(config.sensors.encoders.period, 0.02);
    EXPECT_TRUE(config.sensors.encoders.output.write_csv);
    EXPECT_EQ(config.sensors.encoders.output.path, "encoders.csv");
}

// An explicit robot + encoder section parses every field.
TEST(ExperimentConfigTest, ParsesExplicitRobotAndEncoderSection) {
    rsse::ExperimentConfig config;
    std::string error;
    ASSERT_TRUE(rsse::parse_experiment_config_json(
        R"({"robot": {"wheel_radius": 0.1, "track_width": 0.4, "counts_per_revolution": 1000},
            "sensors": {"encoders": {"enabled": false, "period": 0.05,
               "output": {"format": "none", "path": "enc.csv"}}}})", config, error)) << error;
    EXPECT_DOUBLE_EQ(config.robot.wheel_radius, 0.1);
    EXPECT_DOUBLE_EQ(config.robot.track_width, 0.4);
    EXPECT_DOUBLE_EQ(config.robot.counts_per_revolution, 1000);
    EXPECT_FALSE(config.sensors.encoders.enabled);
    EXPECT_DOUBLE_EQ(config.sensors.encoders.period, 0.05);
    EXPECT_FALSE(config.sensors.encoders.output.write_csv);
    EXPECT_EQ(config.sensors.encoders.output.path, "enc.csv");
}

// Unknown keys are rejected in both sections.
TEST(ExperimentConfigTest, RejectsUnknownRobotAndEncoderKeys) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"robot": {"wheal_radius": 0.1}})", config, error));
    EXPECT_FALSE(rsse::parse_experiment_config_json(
        R"({"sensors": {"encoders": {"nooze": true}}})", config, error));
}

// validate_experiment_config rejects non-positive robot params and encoder period.
TEST(ExperimentConfigTest, ValidatesRobotAndEncoderSettings) {
    rsse::ExperimentConfig config;
    std::string error;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;  // defaults valid
    config.robot.wheel_radius = 0.0;  // must be > 0
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.robot.wheel_radius = 0.05;
    config.robot.counts_per_revolution = -1.0;  // must be > 0
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.robot.counts_per_revolution = 500;
    config.sensors.encoders.period = 0.0;  // must be > 0
    EXPECT_FALSE(rsse::validate_experiment_config(config, error));
    config.sensors.encoders.period = 0.02;
    EXPECT_TRUE(rsse::validate_experiment_config(config, error)) << error;
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_config && ctest --preset debug -R test_config`
Expected: `robot` / `sensors.encoders` 未対応（未知キー拒否・メンバ不在）のためコンパイルエラーまたは FAIL（valid な RED）

- [ ] **Step 3: 設定構造体・パース・検証を実装する**

1. `config.hpp`: `RobotConfig`（既定値は上記。コメントに単位 [m] / [m] / [counts/rev] と「エンコーダ有効時に `EncoderSensor` が使用」）と `EncoderSensorConfig`（`enabled = true` は「GPS と対称に既定有効」、`period = 0.02` は 50 Hz）を追加。`SensorsConfig` に `EncoderSensorConfig encoders;` を追加し、既存コメント「More sensor types (e.g. IMU, encoders)...」を現実に合わせて更新。`ExperimentConfig` にトップレベル `RobotConfig robot;` を追加。`parse_experiment_config_json` のスキーマコメントに `"robot"` ブロックと `"sensors"` 内の `"encoders"`（gps と同形・`period` [s]・`output`）を追記。
2. `config.cpp`: `parse_gps` と対の `parse_robot`（許可キー `{"wheel_radius", "track_width", "counts_per_revolution"}`、プレフィックス `"'robot'"`）と `parse_encoders`（プレフィックス `"'sensors.encoders'"`、許可キー `{"enabled", "period", "output"}`、`parse_output_object` 再利用）を追加。`parse_sensors` の許可キーを `{"gps", "encoders"}` にし `encoders` 分岐を追加。トップレベルパースに `"robot"` 分岐を追加。`validate_experiment_config` に robot 節（`wheel_radius` / `track_width` / `counts_per_revolution` > 0）と encoders 節（`period` > 0）を `robot.*` / `sensors.encoders.*` のエラーメッセージで追加。GPS 節はリファクタせず複製する（既存エラーメッセージ・テストを壊さないため）。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS（全テスト）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/config.hpp \
        library/config.cpp test/test_config.cpp
git commit -m "[add] Add robot and sensors.encoders configuration parsing and validation."
```

### Task 2: EncoderSensor クラス

**Files:**
- Create: `include/robot_simulator_state_estimation/encoder_sensor.hpp`
- Create: `test/test_encoder_sensor.cpp`
- Modify: `test/CMakeLists.txt`（`add_executable` / `target_link_libraries` / `add_test` を既存エントリ同形式で追加）
- Modify: `test/.gitignore`（`!/test_encoder_sensor.cpp`）
- Modify: `include/robot_simulator_state_estimation/.gitignore`（`!/encoder_sensor.hpp`）

**Interfaces:**
- Consumes: `RobotConfig`（Task 1）、`State` / `Observation`（`type.hpp`）、`normalize_angle`（`angle.hpp`）
- Produces: `class EncoderSensor`、`explicit EncoderSensor(const RobotConfig& robot)`、`Observation observe(const State& state)`（stateful。Task 4 が使用）

チック復元の方針（pose 変化 → 車輪変位 → チック）。`prev_` は直近に観測した state（`std::optional<State>`）:
1. 初回観測は `prev_` が空なので state をラッチし `Observation::Zero()`（0 count）を返す。
2. 以降は `Δθ = normalize_angle(θ_now − θ_prev)`、弦長 `c = hypot(x_now − x_prev, y_now − y_prev)`。
3. 車体中心の弧長 `Δs`: `|Δθ| < ε`（例 `1e-9`）なら `Δs = c`、さもなくば `Δs = c · |Δθ| / (2 sin(|Δθ|/2))`（一様円弧の厳密逆変換。小角度では `c` に収束し、その場回転 `c = 0` では `Δs = 0`）。
4. 車輪変位 `Δs_R = Δs + (b/2)·Δθ`、`Δs_L = Δs − (b/2)·Δθ`（`b` は `track_width`。左回転 `Δθ > 0` で外輪である右車輪が進む）。
5. チック `ΔC_R = round(Δs_R · N / (2πr))`、`ΔC_L = round(Δs_L · N / (2πr))`（`N` は `counts_per_revolution`。`round` が量子化 ±0.5 count）。
6. 戻り値は `Observation(ΔC_L, ΔC_R)`。`prev_ = state` を更新して返す。

- [ ] **Step 1: 失敗するテストを書く**

`test/test_gps_sensor.cpp` と同じスタイル（`namespace rsse = robot_simulator_state_estimation;`、コメント付き TEST）で `test/test_encoder_sensor.cpp` を作成。既定と同じ `RobotConfig{0.05, 0.30, 500}` を使う（counts/m = `500/(2π·0.05)` ≈ 1591.549）。State は既存テストの構築規約に従う（以下は `<<` 初期化の例）:

```cpp
// The first observation has no previous state: it latches the state and returns zero counts.
TEST(EncoderSensorTest, FirstObservationIsZero) {
    rsse::EncoderSensor sensor(rsse::RobotConfig{0.05, 0.30, 500});
    rsse::State s; s << 0.0, 0.0, 0.0;
    const rsse::Observation obs = sensor.observe(s);
    EXPECT_DOUBLE_EQ(obs[0], 0.0);
    EXPECT_DOUBLE_EQ(obs[1], 0.0);
}

// Straight-line forward motion: both wheels turn equally.
// 0.02 m * 1591.549 counts/m = 31.83 -> round = 32.
TEST(EncoderSensorTest, StraightLineForwardMotion) {
    rsse::EncoderSensor sensor(rsse::RobotConfig{0.05, 0.30, 500});
    rsse::State prev; prev << 0.0, 0.0, 0.0;
    rsse::State curr; curr << 0.02, 0.0, 0.0;
    sensor.observe(prev);
    const rsse::Observation obs = sensor.observe(curr);
    EXPECT_DOUBLE_EQ(obs[0], 32.0);  // delta_C_L
    EXPECT_DOUBLE_EQ(obs[1], 32.0);  // delta_C_R
}

// Turning in place to the left (delta_theta > 0): the right (outer) wheel turns
// forward, the left (inner) wheel backward. delta_s = 0, delta_s_R = +(b/2)delta_theta.
// 0.0006 m * 1591.549 = 0.955 -> round = 1; left = -1.
TEST(EncoderSensorTest, TurnInPlaceLeftWheelBackward) {
    rsse::EncoderSensor sensor(rsse::RobotConfig{0.05, 0.30, 500});
    rsse::State prev; prev << 0.0, 0.0, 0.0;
    rsse::State curr; curr << 0.0, 0.0, 0.004;
    sensor.observe(prev);
    const rsse::Observation obs = sensor.observe(curr);
    EXPECT_DOUBLE_EQ(obs[0], -1.0);  // delta_C_L
    EXPECT_DOUBLE_EQ(obs[1], 1.0);   // delta_C_R
}

// Sub-count motion quantizes to zero (0.0001 m * 1591.549 = 0.159 -> round = 0).
TEST(EncoderSensorTest, SubCountMotionQuantizesToZero) {
    rsse::EncoderSensor sensor(rsse::RobotConfig{0.05, 0.30, 500});
    rsse::State prev; prev << 0.0, 0.0, 0.0;
    rsse::State curr; curr << 0.0001, 0.0, 0.0;
    sensor.observe(prev);
    const rsse::Observation obs = sensor.observe(curr);
    EXPECT_DOUBLE_EQ(obs[0], 0.0);
    EXPECT_DOUBLE_EQ(obs[1], 0.0);
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --preset debug && cmake --build --preset debug --parallel --target test_encoder_sensor && ctest --preset debug -R test_encoder_sensor`
Expected: `encoder_sensor.hpp` 未作成のためコンパイルエラー（valid な RED）

- [ ] **Step 3: `include/robot_simulator_state_estimation/encoder_sensor.hpp` を実装する**

`gps_sensor.hpp` と同じ header-only 構造。クラスコメントに「観測は真値の軌跡運動から復元した車輪チック増分 `(ΔC_L, ΔC_R)` [count]。stateful（直近 state を保持し増分を積分）。量子化（`std::round`）のみ。加算ノイズ・すべりは未実装（ADR 2026-12-22-encoder-odometry）」と書く。`observe` は non-const（`prev_` を更新）。チック復元は上記 1〜6。`normalize_angle` は `angle.hpp`、`std::round` / `std::hypot` は `<cmath>`。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_encoder_sensor && ctest --preset debug -R test_encoder_sensor`
Expected: PASS（4 テスト）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/encoder_sensor.hpp \
        include/robot_simulator_state_estimation/.gitignore \
        test/test_encoder_sensor.cpp test/CMakeLists.txt test/.gitignore
git commit -m "[add] Add EncoderSensor observing quantized wheel tick increments."
```

### Task 3: EncoderSample と write_encoder_csv

**Files:**
- Modify: `include/robot_simulator_state_estimation/csv_writer.hpp`
- Modify: `library/csv_writer.cpp`
- Test: `test/test_csv_writer.cpp`

**Interfaces:**
- Consumes: `Observation`（`type.hpp`）
- Produces: `struct EncoderSample { double time; Observation observation; }`、`bool write_encoder_csv(const std::string& path, const std::vector<EncoderSample>& samples)`（Task 4 が使用）

- [ ] **Step 1: 失敗するテストを書く**

`test/test_csv_writer.cpp` の `WritesObservationsAndReopens` と同じスタイル（一時ファイル・末尾 `std::remove`）で追加。ヘッダは `"time,delta_counts_left,delta_counts_right"`:

```cpp
TEST(CsvWriterTest, WritesEncoderSamplesAndReopens) {
    const std::string path = "test_csv_writer_encoders.csv";
    const std::vector<rsse::EncoderSample> samples = {
        {0.0, rsse::Observation{0.0, 0.0}},
        {0.02, rsse::Observation{32.0, 32.0}},
    };
    ASSERT_TRUE(rsse::write_encoder_csv(path, samples));
    std::ifstream ifs(path);
    ASSERT_TRUE(static_cast<bool>(ifs)) << "cannot reopen " << path;
    std::string header;
    ASSERT_TRUE(std::getline(ifs, header));
    EXPECT_EQ(header, "time,delta_counts_left,delta_counts_right");
    std::string first_row;
    ASSERT_TRUE(std::getline(ifs, first_row));
    EXPECT_EQ(first_row, "0.000000,0.000000,0.000000");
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
    // ヘッダのみ、データ行 0（空テストは既存と同型）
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

`csv_writer.hpp` に `EncoderSample`（コメント: 「the simulation time and the observed wheel tick increments (ΔC_L, ΔC_R) [counts]」。2 成分目は `Observation` を再利用 — 次元が一致し新規ベクタ型は不要）と `write_encoder_csv` 宣言を追加。`csv_writer.cpp` に `write_observation_csv` と同一のエラー処理・`std::fixed << std::setprecision(6)`・戻り値規約で実装を追加。ヘッダは `"time,delta_counts_left,delta_counts_right\n"`。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel --target test_csv_writer && ctest --preset debug -R test_csv_writer`
Expected: PASS

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/csv_writer.hpp \
        library/csv_writer.cpp test/test_csv_writer.cpp
git commit -m "[add] Add encoder tick observation CSV writer."
```

### Task 4: ExperimentRunner と CLI への組み込み

**Files:**
- Modify: `include/robot_simulator_state_estimation/experiment_runner.hpp`
- Modify: `source/main.cpp`
- Test: `test/test_experiment_runner.cpp`

**Interfaces:**
- Consumes: `EncoderSensor`（Task 2）、`EncoderSample` / `write_encoder_csv`（Task 3）、`RobotConfig` / `EncoderSensorConfig`（Task 1）、既存 `ObservationSchedule`
- Produces: `ExperimentResult::encoder_observations`（`std::vector<EncoderSample>`）、CLI フラグ `--encoders` / `--encoders-period` / `--encoders-out` / `--encoders-output` / `--robot-wheel-radius` / `--robot-track-width` / `--robot-counts-per-revolution`

- [ ] **Step 1: 失敗するテストを書く**

`test/test_experiment_runner.cpp` の既存スタイルで追加:

```cpp
// Encoder enabled (default): encoder_observations is populated on the 0.02 s schedule,
// and the true trajectory / GPS / estimator outputs are unchanged vs. an encoder-disabled run.
TEST(ExperimentRunnerTest, EncoderObservationsRecordedAndOtherOutputsUnchanged) {
    rsse::ExperimentConfig on;   // encoders enabled (default); estimator as in existing tests
    rsse::ExperimentConfig off = on;
    off.sensors.encoders.enabled = false;
    const rsse::ExperimentResult r_on = rsse::ExperimentRunner(on).run();
    const rsse::ExperimentResult r_off = rsse::ExperimentRunner(off).run();
    EXPECT_FALSE(r_on.encoder_observations.empty());
    EXPECT_TRUE(r_off.encoder_observations.empty());
    // True trajectory, GPS observations, and estimates must be identical.
    ASSERT_EQ(r_on.trajectory.size(), r_off.trajectory.size());
    for (std::size_t i = 0; i < r_on.trajectory.size(); ++i) {
        EXPECT_DOUBLE_EQ(r_on.trajectory[i].time, r_off.trajectory[i].time);
        EXPECT_DOUBLE_EQ(r_on.trajectory[i].state[0], r_off.trajectory[i].state[0]);
        EXPECT_DOUBLE_EQ(r_on.trajectory[i].state[1], r_off.trajectory[i].state[1]);
        EXPECT_DOUBLE_EQ(r_on.trajectory[i].state[2], r_off.trajectory[i].state[2]);
    }
    EXPECT_EQ(r_on.observations.size(), r_off.observations.size());
    EXPECT_EQ(r_on.estimates.size(), r_off.estimates.size());
}

// First encoder sample at t = 0 is zero counts (no previous state yet).
TEST(ExperimentRunnerTest, FirstEncoderSampleIsZero) {
    rsse::ExperimentConfig config;  // encoders enabled (default)
    const rsse::ExperimentResult result = rsse::ExperimentRunner(config).run();
    ASSERT_FALSE(result.encoder_observations.empty());
    EXPECT_DOUBLE_EQ(result.encoder_observations.front().observation[0], 0.0);
    EXPECT_DOUBLE_EQ(result.encoder_observations.front().observation[1], 0.0);
}
```

- [ ] **Step 2: ビルドして RED を確認する**

Run: `cmake --build --preset debug --parallel --target test_experiment_runner && ctest --preset debug -R test_experiment_runner`
Expected: `encoder_observations` 未定義のためコンパイルエラー（valid な RED）

- [ ] **Step 3: runner と CLI を実装する**

1. `experiment_runner.hpp`: `ExperimentResult` に `std::vector<EncoderSample> encoder_observations;` を追加。メンバに `EncoderSensor encoder_;`（`config.robot` で初期化）と `std::unique_ptr<ObservationSchedule> encoder_schedule_;`（`config.sensors.encoders.enabled` 時のみ non-null、`period = config.sensors.encoders.period`）を追加。`run()` のループで GPS と同じタイミング処理（t = 0 と schedule due）で `encoder_.observe(simulator_.state())` を呼び `result.encoder_observations.push_back({time, obs})`。**推定器への `update` は行わない**（ログ専用）。エンコーダ無効時は `encoder_schedule_` が null なので何も起きない。
2. `source/main.cpp`: エンコーダ・robot の CLI フラグを GPS と同パターンで実装する。フラグ一覧（既定は全て設定ファイル値）:
   - `--encoders <on|off>` — `require_on_off` でパース、`config.sensors.encoders.enabled` を上書き
   - `--encoders-period <val>` — `config.sensors.encoders.period` を上書き（正値）
   - `--encoders-out <csv|none>` — `config.sensors.encoders.output.write_csv` を上書き
   - `--encoders-output <path>` — `config.sensors.encoders.output.path` を上書き
   - `--robot-wheel-radius <val>` — `config.robot.wheel_radius` を上書き（正値）
   - `--robot-track-width <val>` — `config.robot.track_width` を上書き（正値）
   - `--robot-counts-per-revolution <val>` — `config.robot.counts_per_revolution` を上書き（正値）
   usage 行を GPS 群と並ぶ位置に追加（`--robot-*` は GPS の既存行の直後、`--encoders*` は GPS 群の後に配置）。実行後 `config.sensors.encoders.output.write_csv` なら `write_encoder_csv(config.sensors.encoders.output.path, result.encoder_observations)` を呼び、失敗時は既存 GPS と同様にエラー終了。サマリ行は既存 GPS と同形式（`Encoders: N samples`）で追加する。

- [ ] **Step 4: ビルドして GREEN を確認する**

Run: `cmake --build --preset debug --parallel && ctest --preset debug`
Expected: PASS（全テスト）

- [ ] **Step 5: コミットする**

```bash
git add include/robot_simulator_state_estimation/experiment_runner.hpp \
        source/main.cpp test/test_experiment_runner.cpp
git commit -m "[add] Wire EncoderSensor into ExperimentRunner and CLI."
```

## 完了条件

- [ ] `robot` / `sensors.encoders` 設定がパース・検証され、既定値（r=0.05, b=0.30, N=500、period=0.02、既定有効）で動作する
- [ ] `EncoderSensor` が真値軌跡運動からチック増分を量子化付きで観測し、単体テストが通る
- [ ] `encoders.csv` が書出され、ヘッダ・書式が既存規約に従う
- [ ] CLI フラグ `--encoders` / `--encoders-period` / `--encoders-out` / `--encoders-output` / `--robot-wheel-radius` / `--robot-track-width` / `--robot-counts-per-revolution` が GPS と同パターンで動作し、usage に記載される
- [ ] エンコーダ有効/無効で軌跡・GPS・推定器の出力が完全不変（エンコーダはログ専用）
- [ ] `ctest --preset debug` 全パス、`cmake --preset release` でもビルドが通る